#!/bin/bash
# ============================================================
# slam_pipeline_v2.sh — Unitree Go2 EDU + LiDAR L1
# Versão: yaml-tuned-v1
# ROS2: Foxy
#
# Uso (idêntico ao original):
#   bash /go2_webrtc_ws/slam_pipeline_v2.sh           → Python mode
#   bash /go2_webrtc_ws/slam_pipeline_v2.sh cpp       → C++ mode
#   bash /go2_webrtc_ws/slam_pipeline_v2.sh cpp video → C++ + video
#
# DIFERENÇAS vs slam_pipeline.sh original:
#
#   [4/5] Slicer — 4 mudanças:
#     target_frame: base_link   (era: utlidar_lidar)
#     min_height:   -0.1        (era: 0.5)
#     max_height:    0.4        (era: 0.8)
#     range_min:     0.3        (era: 0.5)
#     range_max:    12.0        (era: 8.0)
#     use_inf:      true        (era: ausente)
#
#   [5/5] SLAM Toolbox — 1 mudança fundamental:
#     Antes: --ros-args -p param:=valor (só 6 parâmetros)
#     Agora: --params-file /go2_webrtc_ws/mapper_params_online_async.yaml
#     Resultado: todos os 40+ parâmetros ativos, incluindo
#     angle_variance_penalty:1.0 e coarse_search_angle_offset:0.349
#     que corrigem o drift rotacional nas curvas.
#
# IGUAL ao original:
#   Modo python/cpp, go2_driver_node, voxel_decoder_cpp,
#   TF publisher, tópicos, estrutura de 5 passos, wait final.
# ============================================================

MODE=${1:-python}
VIDEO=${2:-false}
ROBOT_IP="192.168.123.161"

# Localização do YAML com parâmetros completos do SLAM
SLAM_PARAMS_FILE="/go2_webrtc_ws/mapper_params_online_async.yaml"

# -----------------------------------------------------------
# Parâmetros do slicer (novos valores)
# target_frame=base_link: plano de corte estável mesmo com
# balanço do corpo nas curvas. Antes (utlidar_lidar) o plano
# inclinava junto com o sensor → scans inconsistentes.
# -----------------------------------------------------------
TARGET_FRAME="base_link"
MIN_HEIGHT=-0.1
MAX_HEIGHT=0.4
RANGE_MIN=0.3
RANGE_MAX=12.0

echo "================================================"
echo "SLAM Pipeline v2 — Mode: $MODE | Video: $VIDEO"
echo "YAML: $SLAM_PARAMS_FILE"
echo "================================================"

# Verificação do YAML antes de começar
if [ ! -f "${SLAM_PARAMS_FILE}" ]; then
    echo ""
    echo "╔══════════════════════════════════════════════╗"
    echo "║  ERRO: YAML não encontrado!                  ║"
    echo "║  ${SLAM_PARAMS_FILE}"
    echo "║                                              ║"
    echo "║  Copie o arquivo para o container:           ║"
    echo "║  docker cp mapper_params_online_async.yaml \\ ║"
    echo "║    dev_unitree_go2:${SLAM_PARAMS_FILE}       ║"
    echo "╚══════════════════════════════════════════════╝"
    exit 1
fi
echo "[OK] YAML encontrado."

# -----------------------------------------------------------
# Matar processos anteriores (evita nós duplicados)
# -----------------------------------------------------------
echo "[*] Limpando processos ROS2 anteriores..."
pkill -f "go2_driver\|voxel_decoder\|pointcloud_to_laser\|slam_tool\|static_transform"
sleep 2

# Flag de vídeo
if [ "$VIDEO" = "video" ] || [ "$VIDEO" = "true" ]; then
    ENABLE_VIDEO=true
else
    ENABLE_VIDEO=false
fi

# -----------------------------------------------------------
# [1/5] DRIVER DO ROBÔ — go2_driver_node
# Conecta via WebRTC ao Go2, recebe dados do LiDAR L1 e
# publica a nuvem de pontos em /point_cloud2.
# -----------------------------------------------------------
if [ "$MODE" = "cpp" ]; then
    echo "[1/5] Starting driver (C++ mode, decode_lidar=false)..."
    export LD_LIBRARY_PATH=/opt/wasmtime/lib:$LD_LIBRARY_PATH
    ros2 run go2_robot_sdk go2_driver_node --ros-args \
        -p conn_type:="webrtc" -p robot_ip:="$ROBOT_IP" \
        -p enable_video:=$ENABLE_VIDEO \
        -p decode_lidar:=false -p publish_raw_voxel:=true \
        -r /point_cloud2:=/point_cloud2_driver_dead &
    sleep 10

    # [2/5] Decoder C++
    echo "[2/5] Starting C++ voxel decoder..."
    ros2 run voxel_decoder_cpp voxel_decoder_node &
    sleep 5
else
    echo "[1/5] Starting driver (Python mode, decode_lidar=true)..."
    ros2 run go2_robot_sdk go2_driver_node --ros-args \
        -p conn_type:="webrtc" -p robot_ip:="$ROBOT_IP" \
        -p enable_video:=$ENABLE_VIDEO \
        -p decode_lidar:=true -p publish_raw_voxel:=false &
    sleep 10

    echo "[2/5] (Skipped — Python mode, no C++ decoder needed)"
fi

# -----------------------------------------------------------
# [3/5] STATIC TRANSFORM PUBLISHER
# Posição do LiDAR L1 relativa ao corpo do robô (base_link).
# x=0.289m (à frente), y=0.0m (centro), z=0.08m (altura)
#
# Para verificar se z=0.08 é correto, rode em outro terminal
# COM o pipeline ativo:
#   ros2 run tf2_ros tf2_echo base_link utlidar_lidar
# -----------------------------------------------------------
echo "[3/5] Starting TF publisher..."
ros2 run tf2_ros static_transform_publisher \
    0.289 0.0 0.08 0.0 0.0 0.0 base_link utlidar_lidar &
sleep 2

# -----------------------------------------------------------
# [4/5] POINTCLOUD TO LASERSCAN — com novos parâmetros
# Converte nuvem 3D → LaserScan 2D para o slam_toolbox.
#
# Mudança principal: target_frame=base_link
# Com base_link como referência, min/max height são medidos
# em relação ao centro do corpo — estável independente de
# balanço. Com utlidar_lidar, o plano de corte oscilava
# junto com o sensor durante rotações e balanço lateral.
#
# Outros ajustes:
#   use_inf=true  → sem retorno vira inf (não 0 = obstáculo falso)
#   range_max=12  → mais features para o scan matcher corrigir yaw
# -----------------------------------------------------------
echo "[4/5] Starting pointcloud_to_laserscan..."
ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node \
    --ros-args \
    -p target_frame:=$TARGET_FRAME \
    -p min_height:=$MIN_HEIGHT \
    -p max_height:=$MAX_HEIGHT \
    -p range_min:=$RANGE_MIN \
    -p range_max:=$RANGE_MAX \
    -p use_inf:=true \
    -p angle_min:=-3.14159 \
    -p angle_max:=3.14159 \
    -p angle_increment:=0.00872665 \
    -p scan_time:=0.1 \
    -p concurrency_level:=4 \
    -r cloud_in:=/point_cloud2 \
    -r scan:=/scan &
sleep 2

# -----------------------------------------------------------
# [5/5] SLAM TOOLBOX — async, com arquivo YAML completo
#
# MUDANÇA FUNDAMENTAL:
# Antes: --ros-args -p (6 parâmetros inline, outros 35+ no default)
# Agora: --params-file (todos os 40+ parâmetros do YAML ativos)
#
# Parâmetros críticos que agora estão ativos (antes ficavam
# no default interno do slam_toolbox):
#
#   angle_variance_penalty: 1.0
#     O matcher penaliza 2x mais ângulos errados.
#     Default interno era ~0.5 → aceitava facilmente o ângulo
#     errado da odometria quando as patas escorregavam.
#
#   coarse_search_angle_offset: 0.349 rad (≈20°)
#     O matcher busca a pose correta em uma janela de ±20°.
#     Sem isso, buscava em janela muito pequena e aceitava o
#     ângulo da odometria mesmo quando errado.
#
#   correlation_search_space_resolution: 0.01 (1cm)
#     Matching mais preciso para cada scan.
#
#   use_response_expansion: true
#     Quando o piso reflexivo gera scan fraco, expande a busca
#     em vez de aceitar a pose estimada.
#
# Os parâmetros que você já tinha (resolution, do_loop_closing,
# minimum_travel_distance, minimum_travel_heading) estão todos
# no YAML com os mesmos valores — nada foi perdido.
# -----------------------------------------------------------
echo "[5/5] Starting SLAM toolbox (yaml-tuned-v1)..."
ros2 run slam_toolbox async_slam_toolbox_node \
    --ros-args \
    --params-file ${SLAM_PARAMS_FILE} &
sleep 3

echo ""
echo "================================================"
echo "Pipeline v2 rodando!"
echo ""
echo "Monitoramento (abra em outro terminal):"
echo "  source /env_ros2.sh"
echo "  ros2 topic hz /scan              # deve mostrar ~10Hz"
echo "  ros2 topic hz /map               # deve publicar a cada ~5s"
echo "  ros2 run tf2_ros tf2_echo base_link utlidar_lidar  # TF do LiDAR"
echo ""
echo "RViz2:"
echo "  source /env_ros2.sh && rviz2"
echo "================================================"
echo ""

wait
