#!/bin/bash
# teardown_total.sh — Mata Nav2 + Pipeline SLAM, deixa estado 100% limpo
# Respeita regras criticas:
#   - SIGTERM no go2_driver (NUNCA SIGKILL — sessao WebRTC stale)
#   - 60s de espera apos matar driver (pra robo limpar sessao)
#   - SIGKILL permitido nos auxiliares apos SIGTERM falhar
#
# Uso: bash teardown_total.sh

set -u

CONTAINER=dev_nav2

echo "============================================"
echo "TEARDOWN TOTAL — Nav2 + Pipeline SLAM"
echo "============================================"

# ---------- ETAPA 1: Matar Nav2 (SIGTERM) ----------
echo ""
echo "[1/6] Matando Nav2 (SIGTERM)..."
docker exec $CONTAINER bash -c "pkill -15 -f \
  'nav2_|lifecycle_manager|map_server|amcl|controller_server|planner_server|recoveries_server|bt_navigator|waypoint_follower|nav2_minimal.launch' \
  2>/dev/null"
sleep 5

# ---------- ETAPA 2: SIGKILL no Nav2 que sobreviveu ----------
echo "[2/6] SIGKILL em Nav2 sobreviventes (auxiliares, sem driver)..."
docker exec $CONTAINER bash -c "pkill -9 -f \
  'nav2_|lifecycle_manager|map_server|amcl|controller_server|planner_server|recoveries_server|bt_navigator|waypoint_follower|nav2_minimal.launch' \
  2>/dev/null"
sleep 2

# ---------- ETAPA 3: Matar pipeline SLAM auxiliar (SIGTERM) ----------
echo "[3/6] Matando pipeline SLAM auxiliar (SIGTERM)..."
docker exec $CONTAINER bash -c "pkill -15 -f \
  'voxel_decoder|pointcloud_to_laser|slam_toolbox|static_transform' \
  2>/dev/null"
sleep 3

# ---------- ETAPA 4: SIGKILL em auxiliares teimosos ----------
echo "[4/6] SIGKILL em auxiliares sobreviventes..."
docker exec $CONTAINER bash -c "pkill -9 -f \
  'voxel_decoder|pointcloud_to_laser|slam_toolbox|static_transform' \
  2>/dev/null"
sleep 2

# ---------- ETAPA 5: Matar driver (SIGTERM SEMPRE, NUNCA -9) ----------
echo "[5/6] Matando go2_driver (SIGTERM apenas — NUNCA SIGKILL)..."
docker exec $CONTAINER bash -c "pkill -15 -f 'go2_driver' 2>/dev/null"
echo "      Aguardando 60s pra sessao WebRTC expirar no robo (192.168.123.161)..."
sleep 60

# ---------- ETAPA 6: Limpar logs e validar ----------
echo "[6/6] Limpando logs e validando estado..."
docker exec $CONTAINER bash -c "rm -f /tmp/pipeline.log /tmp/nav2.log /tmp/nav2_dryrun.log /tmp/cmd_vel_out*.log 2>/dev/null"

echo ""
echo "============================================"
echo "VALIDACAO FINAL"
echo "============================================"

# Pipeline SLAM
SLAM_PROCS=$(docker exec $CONTAINER ps -eo pid,stat,cmd | \
  grep -E 'go2_driver|voxel_decoder|slam_toolbox|static_transform|pointcloud_to_laser' | \
  grep -v ' Z' | grep -v grep | wc -l)

# Nav2
NAV2_PROCS=$(docker exec $CONTAINER ps -eo pid,stat,cmd | \
  grep -E 'nav2_|lifecycle_manager|map_server|amcl|controller_server|planner_server|recoveries_server|bt_navigator|waypoint_follower|nav2_minimal.launch' | \
  grep -v ' Z' | grep -v grep | wc -l)

echo ""
echo "Pipeline SLAM vivos: $SLAM_PROCS  (esperado: 0)"
echo "Nav2 vivos:          $NAV2_PROCS  (esperado: 0)"
echo ""

if [ "$SLAM_PROCS" -eq 0 ] && [ "$NAV2_PROCS" -eq 0 ]; then
  echo "✅ ESTADO LIMPO — pode subir pipeline do zero"
else
  echo "❌ AINDA TEM PROCESSO VIVO — investigar manualmente:"
  echo ""
  echo "Pipeline SLAM:"
  docker exec $CONTAINER ps -eo pid,stat,cmd | \
    grep -E 'go2_driver|voxel_decoder|slam_toolbox|static_transform|pointcloud_to_laser' | \
    grep -v ' Z' | grep -v grep
  echo ""
  echo "Nav2:"
  docker exec $CONTAINER ps -eo pid,stat,cmd | \
    grep -E 'nav2_|lifecycle_manager|map_server|amcl|controller_server|planner_server|recoveries_server|bt_navigator|waypoint_follower|nav2_minimal.launch' | \
    grep -v ' Z' | grep -v grep
  echo ""
  echo "Se for so zombie (STAT=Z), pode ignorar — eles nao consomem recursos."
fi
