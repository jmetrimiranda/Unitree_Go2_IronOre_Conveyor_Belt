# Tutorial Completo — Autonomous Navigation no Unitree Go2 EDU

> Validado em 2026-04-28. Imagem `mirandametri/unitree-go2-slam:cpp_concurrency_fix`. ROS 2 Foxy + CycloneDDS + Nav2 + slam_toolbox + AMCL.

Este tutorial leva você do **container parado** até o **robô andando autônomo respondendo a 2D Goal Pose no RViz**. Cobre os 10 problemas que enfrentei na sessão real, com workarounds testados.

---

## Visão geral do fluxo

```
[Pipeline SLAM com slam_toolbox]  →  [Mapeamento manual + RViz]  →  [Salvar mapa]
                                                                          ↓
                                                          [Matar slam_toolbox]
                                                                          ↓
                                                          [Subir Nav2 com mapa salvo]
                                                                          ↓
                                          [Bootstrap AMCL via /initialpose YAML]
                                                                          ↓
                                          [RViz com LIBGL_ALWAYS_SOFTWARE=1]
                                                                          ↓
                                  [Refinar pose com 2D Pose Estimate]
                                                                          ↓
                                              [2D Goal Pose → robô anda autônomo]
```

---

## Pré-requisitos físicos (CRÍTICOS)

| Item | Status |
|------|--------|
| Robô Go2 EDU **ligado** e **em pé** | ✅ |
| Bateria **>30%** ou cabo de alimentação conectado e **estável** (cabo solto = robô desliga no meio) | ✅ |
| App Unitree no celular **TOTALMENTE FECHADO** (compete pela sessão WebRTC e quebra o handshake) | ✅ |
| Robô conectado na rede 192.168.123.x via Wi-Fi | ✅ |
| Espaço físico **≥ 5 × 5 m** com **possibilidade de fechar loop** caminhando | ✅ |
| Você fisicamente perto do robô durante toda a operação (kill switch manual) | ✅ |

**Ambiente de rede:**
- Robô: `192.168.123.161` (WebRTC)
- Host: interface `enp1s0`, ROS_DOMAIN_ID=42, RMW=`rmw_cyclonedds_cpp`

---

## Pré-requisitos software

### Container Docker
```bash
docker ps | grep dev_nav2
```
Esperado: `dev_nav2` Up, imagem `mirandametri/unitree-go2-slam:cpp_concurrency_fix`. Se não estiver rodando:
```bash
docker run -it -d --name dev_nav2 --network host --privileged \
    --restart unless-stopped \
    mirandametri/unitree-go2-slam:cpp_concurrency_fix tail -f /dev/null
```

### Setup obrigatório em cada novo shell DENTRO do container
```bash
source /env_ros2.sh
export LD_LIBRARY_PATH=/opt/wasmtime/lib:$LD_LIBRARY_PATH
```

> **Por que LD_LIBRARY_PATH?** O `voxel_decoder_cpp` usa WASM via `wasmtime` que vive em `/opt/wasmtime/lib`. Sem isso, o decoder não inicia e `/point_cloud2` fica vazio.

---

## Etapa 1 — Validar estado limpo

### O que é
Antes de tudo, garantir que não tem nenhum processo de pipeline ou Nav2 sobrando da sessão anterior. Sobreposição = problemas de tópicos duplicados, taxa de /scan dobrada, tudo quebrado.

### Comando
```bash
echo "=== Pipeline procs (esperado: 0) ==="
docker exec dev_nav2 ps -eo pid,stat,cmd | \
  grep -E 'go2_driver|voxel_decoder|slam_toolbox|static_transform|pointcloud_to_laser' | \
  grep -v ' Z' | grep -v grep | wc -l

echo "=== Nav2 procs (esperado: 0) ==="
docker exec dev_nav2 ps -eo pid,stat,cmd | \
  grep -E 'nav2_|lifecycle_manager|map_server|amcl|controller_server|planner_server|recoveries_server|bt_navigator|waypoint_follower' | \
  grep -v ' Z' | grep -v grep | wc -l
```

### O que esperar
Ambos retornam `0`.

### Problemas comuns

| Sintoma | Causa provável | Solução |
|---------|----------------|---------|
| Pipeline retorna >0 | Sessão anterior não foi parada | SIGTERM graceful (próximo bloco) |
| Nav2 retorna >0 | Idem | SIGTERM graceful |
| Filtro mostra processos com `<defunct>` | Zombies (inofensivos, init mínimo do container) | O filtro `grep -v ' Z'` já exclui — pode ignorar |

### Limpeza graceful (se algum proc sobrou)
```bash
# Mata Nav2 primeiro
docker exec dev_nav2 bash -c "pkill -15 -f \
  'nav2_|lifecycle_manager|controller_server|planner_server|recoveries_server|bt_navigator|waypoint_follower|map_server|amcl' \
  2>/dev/null"
sleep 6

# Depois mata pipeline (driver SEMPRE com SIGTERM, nunca SIGKILL)
docker exec dev_nav2 bash -c "pkill -15 -f \
  'go2_driver|voxel_decoder|pointcloud_to_laser|slam_toolbox|static_transform' \
  2>/dev/null"
echo "Aguardando 60s pra sessão WebRTC expirar no robô..."
sleep 60
```

> ⚠️ **NUNCA `pkill -9` no `go2_driver_node`**. SIGKILL deixa sessão WebRTC stale em `192.168.123.161`. Próximo handshake falha com `Failed to complete encrypted handshake: Remote end closed connection without response`. Sempre SIGTERM (`-15`) + esperar 60s.

---

## Etapa 2 — Subir pipeline SLAM (com slam_toolbox para mapeamento)

### O que é
Sobe os 5 componentes em ordem (driver → decoder → static_tf → slicer → slam_toolbox) que produzem `/odom`, `/scan`, `/map` e a TF tree que o slam_toolbox precisa.

### Comando
```bash
docker exec dev_nav2 bash -c "rm -f /tmp/pipeline.log"

docker exec -d dev_nav2 bash -c "source /env_ros2.sh && \
  export LD_LIBRARY_PATH=/opt/wasmtime/lib:\$LD_LIBRARY_PATH && \
  bash /go2_webrtc_ws/slam_pipeline_v2.sh cpp > /tmp/pipeline.log 2>&1"

echo "Aguardando 30s pro pipeline estabilizar..."
sleep 30
```

### O que esperar
Driver validado em ~10-15s:
```bash
docker exec dev_nav2 grep "validated and ready" /tmp/pipeline.log
# [INFO] [...] [go2_driver_node]: Robot 0 validated and ready
```

### Problemas comuns

| Sintoma | Causa provável | Solução |
|---------|----------------|---------|
| `Failed to complete encrypted handshake: Remote end closed connection without response` | App Unitree aberto OU sessão WebRTC stale do robô | Fecha app, mata pipeline com SIGTERM, espera 60s, re-sobe. Máximo 2 tentativas — se falhar, peça pro usuário fechar/reabrir o app no celular |
| `validated and ready` nunca aparece no log | Pipeline não subiu | Verifica `docker exec dev_nav2 cat /tmp/pipeline.log` pra erros de launch |
| Pipeline duplica (20 procs em vez de 10) | `docker exec -d` rodou 2x sem matar o anterior | **Sempre verifica `ps \| wc -l` antes de cada `docker exec -d`** — se já tem pipeline vivo, mata primeiro |
| Driver sobe mas slicer não | LD_LIBRARY_PATH ausente | Conferir que `export LD_LIBRARY_PATH=/opt/wasmtime/lib:$LD_LIBRARY_PATH` está no `bash -c` |

---

## Etapa 3 — Validar pipeline (9 checks)

### O que é
Confirmar que cada componente está produzindo dados na taxa esperada antes de mapear. Pular essa etapa = mapa quebrado.

### Comando

```bash
echo "=== 1. Driver validado? ==="
docker exec dev_nav2 grep -E "validated and ready|Failed to complete" /tmp/pipeline.log | tail -3

echo ""
echo "=== 2. Procs (esperado: 10) ==="
docker exec dev_nav2 ps -eo pid,stat,cmd | \
  grep -E 'go2_driver|voxel_decoder|slam_toolbox|static_transform|pointcloud_to_laser' | \
  grep -v ' Z' | grep -v grep | wc -l

echo ""
echo "=== 3. /scan Hz (esperado 7.0-7.6) ==="
docker exec dev_nav2 bash -c "source /env_ros2.sh && \
  python3 /tmp/hz_measure.py /scan sensor_msgs/msg/LaserScan 15 2>&1 | grep '/scan:'"

echo ""
echo "=== 4. /point_cloud2 Hz (esperado 7.5-7.7) ==="
docker exec dev_nav2 bash -c "source /env_ros2.sh && \
  python3 /tmp/hz_measure.py /point_cloud2 sensor_msgs/msg/PointCloud2 10 2>&1 | grep '/point_cloud2:'"

echo ""
echo "=== 5. /odom Hz (esperado ~18) ==="
docker exec dev_nav2 bash -c "source /env_ros2.sh && \
  python3 /tmp/hz_measure.py /odom nav_msgs/msg/Odometry 10 2>&1 | grep '/odom:'"

echo ""
echo "=== 6. TF map->odom (X,Y proximos de 0) ==="
docker exec dev_nav2 bash -c "source /env_ros2.sh && \
  timeout 5 ros2 run tf2_ros tf2_echo map odom 2>&1 | grep 'Translation' | head -2"

echo ""
echo "=== 7. Drops sanity filter (esperado: 0) ==="
docker exec dev_nav2 grep -c "Dropping frame" /tmp/pipeline.log

echo ""
echo "=== 8. Concurrency no slicer (esperado: concurrency_level:=4) ==="
docker exec dev_nav2 ps -eo pid,stat,cmd | grep 'pointcloud_to_laserscan' | \
  grep 'concurrency_level' | grep -v ' Z' | grep -v grep | wc -l

echo ""
echo "=== 9. frame_id /scan (esperado: base_link) ==="
docker exec dev_nav2 bash -c "source /env_ros2.sh && \
  timeout 5 ros2 topic echo /scan sensor_msgs/msg/LaserScan 2>&1 | grep -m1 'frame_id'"
```

### Critérios de aprovação

| # | Métrica | Saudável | Problema |
|---|---------|----------|----------|
| 1 | Driver | `Robot 0 validated and ready` | `Failed to complete encrypted handshake` |
| 2 | Processos | 10 (5 pares) | 20 = duplicado, <10 = nó faltando |
| 3 | `/scan` | 7.0-7.6 Hz | <5 Hz = gargalo no slicer; ~14 Hz = pipeline duplicado |
| 4 | `/point_cloud2` | 7.5-7.7 Hz | <5 Hz = decoder travado |
| 5 | `/odom` | ~18 Hz | <10 Hz = problema na rede WebRTC |
| 6 | TF `map->odom` | X,Y entre -0.1 e 0.1 | Valores grandes = SLAM desalinhado |
| 7 | Drops | 0 | >0 = decoder cuspindo posições absurdas |
| 8 | Concurrency | `concurrency_level:=4` na cmdline | Ausente = fix não aplicado |
| 9 | frame_id `/scan` | `base_link` | Outro = static TF não publicou |

### Problemas comuns

| Sintoma | Causa | Solução |
|---------|-------|---------|
| `ros2 topic hz` retorna nada | QoS gotcha — `/scan`, `/point_cloud2`, `/utlidar/voxel_map_compressed` são todos **BEST_EFFORT**. `ros2 topic hz` default é Reliable | Usar `/tmp/hz_measure.py` (já existe no container, usa `qos_profile_sensor_data`) |
| /scan ~14Hz | Pipeline duplicado | Mata tudo, aguarda 60s, re-sobe |
| /scan <5Hz | Slicer com `concurrency_level:=1` | Verifica linha 158 do `slam_pipeline_v2.sh:=4` |
| TF map→odom Z=-0.38 | Conhecido (offset do static TF base_link→utlidar_lidar com z=0.08 vs URDF z=-0.046825) | Não impede Nav2 2D — AMCL usa só 2D. Não corrigir agora |

---

## Etapa 4 — Mapeamento

### O que é
Você caminha com o robô (em modo guiado, normalmente carregando ou usando o controle remoto), e o slam_toolbox constrói o mapa em tempo real.

### Configurar RViz pra mapeamento
Em outro terminal **no host**:
```bash
docker exec -it dev_nav2 bash -c "source /env_ros2.sh && rviz2"
```

No RViz:
1. **Global Options → Fixed Frame**: `map`
2. **Add → By topic → /map → Map**
   - **Durability Policy**: `Transient Local` (importante! sem isso, mapa não aparece)
3. **Add → By topic → /scan → LaserScan**
   - **Reliability Policy**: `Best Effort` (sem isso, /scan não aparece)

### Caminhada
| Diretriz | Por quê |
|----------|---------|
| Velocidade ~0.3 m/s (devagar) | slam_toolbox precisa de tempo pra fazer scan matching |
| Pausa 2s antes de cada curva | Reduz drift rotacional |
| Cobrir área **≥ 5 × 5 m** | Nav2 precisa de contexto pra navegar |
| **Fechar loop** (passar 2× pelo mesmo lugar) | Loop closure corrige drift acumulado |
| 3-4 minutos é suficiente | Mais tempo = mais drift, menos tempo = cobertura insuficiente |

### Problemas comuns

| Sintoma | Causa | Solução |
|---------|-------|---------|
| Mapa não aparece no RViz | Durability `Volatile` | Mudar pra `Transient Local` no display |
| Mapa torce/distorce | Curva muito rápida ou drift acumulado | Caminha de volta pelo mesmo trajeto pra dar oportunidade de loop closure |
| Mapa não cresce ao caminhar | Driver Z diferente do URDF (conhecido), ou robô andando muito rápido | Verificar TF map→odom (etapa 3 check 6); se TF X/Y crescer mas mapa não, problema novo |
| `/scan` aparece desalinhado das paredes | Drift forte | Reiniciar mapeamento (matar pipeline, esperar 60s, re-subir) |

---

## Etapa 5 — Salvar mapa

### O que é
slam_toolbox tem 2 services pra serializar: `save_map` (salva PGM + YAML pro Nav2 usar) e `serialize_map` (salva pose graph pra continuar mapeando depois). **Os dois são necessários.**

### Comando
```bash
export MAP_NAME=meu_mapa  # ESCOLHE O NOME ANTES

docker exec dev_nav2 mkdir -p /go2_webrtc_ws/maps/$MAP_NAME

# 1. Salva pgm + yaml (Nav2 usa estes)
docker exec dev_nav2 bash -c "source /env_ros2.sh && \
  ros2 service call /slam_toolbox/save_map \
  slam_toolbox/srv/SaveMap \
  \"{name: {data: \\\"/go2_webrtc_ws/maps/$MAP_NAME/$MAP_NAME\\\"}}\""

# 2. Serializa pose graph
docker exec dev_nav2 bash -c "source /env_ros2.sh && \
  ros2 service call /slam_toolbox/serialize_map \
  slam_toolbox/srv/SerializePoseGraph \
  \"{filename: \\\"/go2_webrtc_ws/maps/$MAP_NAME/$MAP_NAME\\\"}\""

# 3. Confirmar 4 arquivos criados
docker exec dev_nav2 ls -la /go2_webrtc_ws/maps/$MAP_NAME/

# 4. Mostrar dimensões e origin
docker exec dev_nav2 cat /go2_webrtc_ws/maps/$MAP_NAME/$MAP_NAME.yaml
```

### O que esperar
4 arquivos no diretório:
- `$MAP_NAME.yaml` — metadata
- `$MAP_NAME.pgm` — imagem do mapa
- `$MAP_NAME.data` — dados serializados
- `$MAP_NAME.posegraph` — pose graph

YAML deve ter `resolution`, `origin`, `occupied_thresh`, `free_thresh`.

### Problemas comuns

| Sintoma | Causa | Solução |
|---------|-------|---------|
| Service call trava sem resposta | `slam_toolbox` morto antes de salvar | NUNCA matar `slam_toolbox` antes de salvar — services precisam dele vivo |
| Service responde mas só 2 arquivos criados (sem .data/.posegraph) | Esqueceu o `serialize_map` | Rodar o segundo service call |
| `$MAP_NAME` vazio | Esqueceu o `export` | Rodar `export MAP_NAME=meu_mapa` antes |
| Backup do mapa antigo seria útil | — | `docker exec dev_nav2 cp -r /go2_webrtc_ws/maps/MAPA_ANTIGO /go2_webrtc_ws/maps/backup/` |

---

## Etapa 6 — Matar slam_toolbox

### Por quê?
**slam_toolbox e AMCL conflitam.** Ambos publicam TF `map → odom`. Se rodarem simultâneos, a TF oscila entre as duas fontes e o Nav2 enlouquece. Tem que matar o slam_toolbox antes de subir o Nav2.

### Comando
```bash
docker exec dev_nav2 bash -c "pkill -15 -f slam_toolbox 2>/dev/null"
sleep 4

# Confirmar 8 procs vivos (sem slam_toolbox)
docker exec dev_nav2 ps -eo pid,stat,cmd | \
  grep -E 'go2_driver|voxel_decoder|slam_toolbox|static_transform|pointcloud_to_laser' | \
  grep -v ' Z' | grep -v grep | wc -l
# Esperado: 8

# Confirmar slam_toolbox MORTO
docker exec dev_nav2 bash -c "ps -eo pid,stat,cmd | grep slam_toolbox | grep -v ' Z' | grep -v grep || echo MORTO"
# Esperado: MORTO
```

### O que NÃO morre
Driver, voxel_decoder, static_transform_publisher (base_link→utlidar_lidar), pointcloud_to_laserscan — todos ainda vivos. AMCL precisa do `/scan` e do `/odom`.

### Problemas comuns

| Sintoma | Causa | Solução |
|---------|-------|---------|
| Pipeline retorna 9 procs (slam_toolbox ainda vivo) | SIGTERM não pegou | `docker exec dev_nav2 bash -c "pkill -9 -f slam_toolbox"` (SIGKILL OK pra slam_toolbox, **NUNCA pro driver**) |
| Pipeline retorna <8 procs | Algo mais morreu junto | Re-subir pipeline inteiro |

---

## Etapa 7 — Subir Nav2 com mapa salvo

### O que é
Sobe 9 nós Nav2 (map_server, amcl, planner_server, controller_server, recoveries_server, bt_navigator, waypoint_follower, 2× lifecycle_manager) usando o launch file `nav2_minimal.launch.py` e o mapa salvo.

### Comando
```bash
export MAP_NAME=meu_mapa  # MESMO NOME do salvar

docker exec dev_nav2 bash -c "rm -f /tmp/nav2.log"

docker exec -d dev_nav2 bash -c "source /env_ros2.sh && \
  ros2 launch /go2_webrtc_ws/launch/nav2_minimal.launch.py \
  map:=/go2_webrtc_ws/maps/$MAP_NAME/$MAP_NAME.yaml \
  > /tmp/nav2.log 2>&1"

echo "Aguardando 25s pra Nav2 ativar lifecycle..."
sleep 25

echo "=== Nav2 procs (esperado: ~11) ==="
docker exec dev_nav2 ps -eo pid,stat,cmd | \
  grep -E 'nav2_|lifecycle_manager|map_server|amcl|controller_server|planner_server|recoveries_server|bt_navigator|waypoint_follower' | \
  grep -v ' Z' | grep -v grep | wc -l

echo "=== Lifecycle map_server e amcl ==="
docker exec dev_nav2 bash -c "source /env_ros2.sh && \
  for node in map_server amcl; do
    state=\$(timeout 3 ros2 lifecycle get /\$node 2>&1 | grep -oE 'active|inactive|unconfigured' | head -1)
    echo \"\$node: \$state\"
  done"
```

### O que esperar
- ~11 procs Nav2 vivos
- `map_server: active`
- `amcl: active`
- Outros nós (planner, controller, recoveries, bt_navigator) **estarão active mas vão ficar bloqueados** esperando TF `map → odom` (que só existe quando AMCL recebe pose inicial — **etapa 8**). É normal.

### Problemas comuns

| Sintoma | Causa | Solução |
|---------|-------|---------|
| `ros2 lifecycle get /planner_server` trava | Nó está bloqueado no callback do costmap esperando TF map | **Não é bug** — AMCL ainda não tem pose. Próxima etapa resolve |
| `Failed to find file ...yaml` | Path do mapa errado | Confirmar que `$MAP_NAME` é o mesmo da etapa 5 e o diretório existe |
| `map_server: unconfigured` | Lifecycle não transicionou | Olhar `/tmp/nav2.log` pra erro específico |
| AMCL não cria | Conflito com slam_toolbox ainda vivo | Confirmar etapa 6 (slam_toolbox MORTO) |

---

## Etapa 8 — Bootstrap AMCL via /initialpose

### O que é
AMCL não publica TF `map → odom` enquanto não recebe uma pose inicial. **Sem essa TF, o Nav2 não funciona.** Você pode setar a pose:
- (a) Via RViz com 2D Pose Estimate (mas RViz precisa do mapa visível antes — chicken-and-egg)
- (b) Via terminal publicando `/initialpose` direto — método mais robusto pra bootstrap

### Por que YAML em arquivo?
Inline com `ros2 topic pub --once "..."` quebra o YAML quando passa pelo `docker exec` (escape de aspas vira inferno). Solução: YAML em arquivo, lido com `cat`.

### Comando
```bash
# 1. Cria o YAML
docker exec dev_nav2 bash -c "cat > /tmp/initialpose.yaml <<'EOF'
header:
  frame_id: map
pose:
  pose:
    position: {x: 0.0, y: 0.0, z: 0.0}
    orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
  covariance: [0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0685]
EOF"

# 2. Publica
docker exec -d dev_nav2 bash -c "source /env_ros2.sh && \
  ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \"\$(cat /tmp/initialpose.yaml)\" \
  > /tmp/initialpose_pub.log 2>&1"

sleep 6

# 3. Confirma AMCL aceitou
docker exec dev_nav2 grep "Setting pose" /tmp/nav2.log | tail -3

# 4. Confirma TF map->odom existe
docker exec dev_nav2 bash -c "source /env_ros2.sh && \
  timeout 4 ros2 run tf2_ros tf2_echo map odom 2>&1 | grep 'Translation' | head -1"

# 5. Lifecycle 6/6 active agora destrava
docker exec dev_nav2 bash -c "source /env_ros2.sh && \
  for node in map_server amcl planner_server controller_server recoveries_server bt_navigator; do
    state=\$(timeout 3 ros2 lifecycle get /\$node 2>&1 | grep -oE 'active|inactive|unconfigured' | head -1)
    echo \"\$node: \$state\"
  done"
```

### O que esperar
- `[amcl] Setting pose: 0.000 0.000 0.000` no nav2.log
- `Translation: [-0.x, 0.y, -0.378]` (valores != 0, com Z conhecido em -0.38)
- 6 nós **active** no lifecycle

### Sobre a pose (0,0,0)
É um **chute inicial**. Provavelmente está errada (o robô não está exatamente em (0,0) do mapa). Mas é o suficiente pra AMCL começar — você refina depois com 2D Pose Estimate no RViz.

Se quiser publicar uma pose mais próxima da realidade, edite o `position` e `orientation`:
- `position.x, y` em metros no frame `map`
- `orientation` em quaternion (use `(0, 0, 0, 1)` pra yaw=0; calcule outros yaws com `(0, 0, sin(yaw/2), cos(yaw/2))`)

### Problemas comuns

| Sintoma | Causa | Solução |
|---------|-------|---------|
| `yaml.parser.ParserError: expected '<document start>'` | Tentou inline com aspas | Usar YAML em arquivo (jeito acima) |
| AMCL não publica `Setting pose` | Pipeline /odom morto, ou nav2 não subiu | Verificar `/odom` Hz na etapa 3 e que AMCL está active |
| TF map→odom continua "Invalid frame ID" | Pose não foi publicada com sucesso | Repetir etapa 8 |

---

## Etapa 9 — RViz para navegação (com workarounds)

### Por quê precisa de workarounds?
Dois bugs do RViz Foxy + CycloneDDS aparecem aqui:

**Bug 1**: Múltiplos displays Map (`/map` + `/global_costmap` + `/local_costmap`) causam erro de shader OpenGL: `active samplers with a different type refer to the same texture image unit`. Os mapas ficam invisíveis.

**Bug 2**: `map_server` publica `/map` com `Reliable + Transient_Local` (latched). Subscribers do RViz que conectam **depois** do publish inicial não recebem a mensagem latched, mesmo com QoS correto.

### Comando
```bash
# Fecha qualquer RViz aberto (no terminal do RViz: Ctrl+C ou X na janela)

# Abre RViz com SOFTWARE RENDERING (workaround do bug 1)
docker exec -it dev_nav2 bash -c "source /env_ros2.sh && \
  export LIBGL_ALWAYS_SOFTWARE=1 && \
  rviz2"
```

### Configuração no RViz (UM display por vez)

1. **Global Options → Fixed Frame**: `map`
2. **Add → By topic → /map → Map**
   - **Durability Policy**: `Transient Local` (sem isso = bug 2)
   - **Color Scheme**: `map`

> Se mapa **não aparece** mesmo com Transient Local, executa o **workaround do bug 2** — força map_server a re-publicar:
> ```bash
> docker exec dev_nav2 bash -c "source /env_ros2.sh && \
>   ros2 lifecycle set /map_server deactivate; sleep 3; \
>   ros2 lifecycle set /map_server activate"
> ```
> Mapa aparece em ~2s.

3. **Add → By topic → /scan → LaserScan**
   - **Reliability Policy**: `Best Effort`
4. **Add → By topic → /particlecloud → PoseArray**
   - **Color**: vermelho (verde fica difícil de ver no mapa)

### NÃO adicionar (causa bug 1):
- `/global_costmap/costmap → Map`
- `/local_costmap/costmap → Map`
- `/plan → Path` (sem goal, só polui o log com "Message Filter dropping...")

Se quiser testar costmaps depois que tudo estiver funcionando, adiciona UM por vez. Se travar o shader, remove.

### Problemas comuns

| Sintoma | Causa | Solução |
|---------|-------|---------|
| Tela cinza com `Frame [map] does not exist` | TF `map → odom` não existe ainda | Refazer etapa 8 (bootstrap AMCL) |
| Mapa Width=0, Height=0 com Transient Local | Bug 2 do CycloneDDS | Forçar republish com deactivate→activate |
| Erro `active samplers with a different type` no log | Bug 1 do shader | Usar `LIBGL_ALWAYS_SOFTWARE=1` ou remover Map displays extras |
| /scan invisível | QoS Reliable em vez de Best Effort | Mudar Reliability Policy |
| RViz lento com software rendering | Software rendering = renderização CPU | Aceitar a perda de FPS — mais lento mas estável |

---

## Etapa 10 — Refinar pose com 2D Pose Estimate

### O que é
A pose (0,0,0) que você publicou na etapa 8 quase certamente está errada. O robô está fisicamente em outro lugar. Você refina manualmente clicando no RViz onde o robô **realmente** está.

### Como fazer
1. Olha o robô fisicamente — onde está? Em que direção aponta?
2. No RViz, identifica essa posição no mapa
3. Clica no botão **2D Pose Estimate** (toolbar)
4. **Click + arrasta** no mapa:
   - Click inicial = posição (x, y) do robô
   - Direção do drag = orientação (yaw — direção que o robô aponta)
5. Solta o mouse
6. Espera ~10-15s

### O que esperar
- **/scan deve "colar" nas paredes do mapa** — sinal de boa localização
- Particle cloud (vermelho) começa espalhada e converge conforme o robô se move
- Logs do RViz: `Setting estimate pose: Frame:map, Position(x, y, 0), Orientation(...)`

### A particle cloud não converge sem movimento — comportamento normal
Com robô parado, AMCL não consegue distinguir partículas (todas com score similar). A cloud só colapsa quando o robô começa a andar (primeiro 2D Goal Pose resolve isso).

### Problemas comuns

| Sintoma | Causa | Solução |
|---------|-------|---------|
| /scan continua deslocado das paredes | Pose publicada ainda errada, ou orientação inversa (180°) | Repetir 2D Pose Estimate prestando atenção na direção do drag |
| /scan colado em paredes mas em lugar errado | Robô está num lugar simétrico (corredor sem features) | Aceitar — AMCL convergerá com movimento |
| Particle cloud espalhada por toda a sala | Covariância muito alta (default OK) | Repetir Pose Estimate em pose mais precisa |

---

## Etapa 11 — 2D Goal Pose (autonomous navigation)

### O que é
Você marca um destino no mapa, Nav2 planeja e executa a rota. Robô anda autônomo até chegar lá.

### Antes do primeiro goal
Inicia monitor de `/cmd_vel_out` (twists que Nav2 manda pro driver) pra debug:
```bash
docker exec dev_nav2 bash -c "rm -f /tmp/cmd_vel_out.log"

docker exec -d dev_nav2 bash -c "source /env_ros2.sh && \
  timeout 120 ros2 topic echo /cmd_vel_out > /tmp/cmd_vel_out.log 2>&1"
```

### Como marcar
1. Clica em **2D Goal Pose** (toolbar)
2. **Click + arrasta** no mapa:
   - Click inicial = onde quer que o robô vá
   - Direção do drag = orientação final desejada
3. Solta

### O que esperar
- **Path verde** aparece (rota planejada pelo planner_server)
- Robô começa a se mover
- Particle cloud colapsa (AMCL convergindo com movimento)
- Robô para no destino quando chega (~5-15s dependendo da distância)

### Sequência incremental sugerida
| Goal | Distância | Direção | Por quê |
|------|-----------|---------|---------|
| 1 | ~50 cm | Reta | Validação básica do controller |
| 2 | ~1 m | Reta | Confirma controller estável |
| 3 | ~50 cm + 90° | Curva | Testa rotação |
| 4 | Pro corredor | Reta | Teste do `inflation_radius` (passar passagem estreita) |
| 5 | Volta pro cômodo | Reta | Loop completo |

### Kill switch de emergência
Se o robô sair do controle (anda errado, oscila, vai contra parede), **mata o controller imediatamente**:
```bash
docker exec dev_nav2 bash -c "pkill -15 -f 'controller_server' 2>/dev/null"
```
Robô para de receber `/cmd_vel_out`. Pipeline e resto do Nav2 continuam vivos, mas você não consegue mais mandar goals até subir Nav2 de novo.

### Problemas comuns

| Sintoma | Causa | Solução |
|---------|-------|---------|
| Path verde não aparece | Goal fora do mapa, ou em região "Unknown" | Marca goal em área conhecida (cinza claro) |
| Path aparece mas robô não anda | Footprint do robô em colisão (em cima de obstáculo no costmap) | Refazer 2D Pose Estimate — pose AMCL provavelmente errada |
| Robô anda mas não chega | Goal_checker tolerance restrito | Edita `goal_checker.tolerance` no nav2_params.yaml (default 0.25m) |
| Robô trava em corredor estreito | `inflation_radius` muito alto | Reduzir (default era 0.55, agora 0.25 — pode descer mais até 0.20 se ainda travar) |
| Robô oscila parado | Controller PID instável | Aumentar `transform_tolerance` (default 0.2 → tentar 0.5), reduzir `controller_frequency` |
| Recovery behaviors disparando muito (Spin/BackUp) | AMCL perdeu localização | Refazer 2D Pose Estimate, reiniciar Nav2 se persistir |

### Análise do log cmd_vel_out (após o goal)
```bash
echo "=== Linhas totais cmd_vel_out ==="
docker exec dev_nav2 wc -l /tmp/cmd_vel_out.log

echo "=== Twists com velocidade linear x > 0.05 ==="
docker exec dev_nav2 grep -B1 -A1 "x: 0\.[1-9]" /tmp/cmd_vel_out.log | head -30
```

---

## Persistência pós-sucesso (opcional)

Quando Nav2 estiver validado com sequência de goals OK, comita o estado do container pra preservar:
```bash
docker commit dev_nav2 mirandametri/unitree-go2-slam:nav2-working
docker push mirandametri/unitree-go2-slam:nav2-working &
```

Se o container morrer ou for recriado depois, basta rodar:
```bash
docker run -it -d --name dev_nav2 --network host --privileged \
    --restart unless-stopped \
    mirandametri/unitree-go2-slam:nav2-working tail -f /dev/null
```

---

## Tuning de parâmetros

Todos os tunings vivem em `/go2_webrtc_ws/config/nav2_params.yaml` (316 linhas) **DENTRO do container**. Edita com:
```bash
docker exec -it dev_nav2 nano /go2_webrtc_ws/config/nav2_params.yaml
# ou
docker exec -it dev_nav2 vi /go2_webrtc_ws/config/nav2_params.yaml
```

> ⚠️ **Sempre faz backup antes de editar:**
> ```bash
> docker exec dev_nav2 cp /go2_webrtc_ws/config/nav2_params.yaml \
>   /go2_webrtc_ws/config/nav2_params.yaml.bak.$(date +%s)
> ```

> ⚠️ **Após editar, precisa reiniciar o Nav2** (não tem hot-reload):
> ```bash
> # Mata Nav2
> docker exec dev_nav2 bash -c "pkill -15 -f \
>   'nav2_|lifecycle_manager|controller_server|planner_server|recoveries_server|bt_navigator|waypoint_follower|map_server|amcl' 2>/dev/null"
> sleep 6
> # Re-sobe Nav2 (etapa 7)
> ```

### 1. Velocidade do robô (controller_server / DWB)

```yaml
controller_server:
  ros__parameters:
    FollowPath:
      max_vel_x: 0.3        # m/s - velocidade linear máxima (atual conservador)
      min_vel_x: 0.0
      max_vel_y: 0.0        # mantém em 0 (Go2 é differential drive)
      max_vel_theta: 0.5    # rad/s - velocidade angular máxima
      acc_lim_x: 2.5        # aceleração linear máxima
      acc_lim_theta: 3.2    # aceleração angular máxima
```

**Como aumentar a velocidade que vai para o robô:**
- Linear: aumenta `max_vel_x` de `0.3` para `0.5` ou `0.7` (Go2 walk speed máximo seguro)
- Angular: aumenta `max_vel_theta` de `0.5` para `0.8` ou `1.0`
- Aceleração: aumenta `acc_lim_x` de `2.5` para `3.0` (responde mais rápido)

**Atenção**: Nav2 publica `/cmd_vel_out` na frequência `controller_frequency` (3.0 Hz aqui — bem baixo). Se aumentar velocidade, aumentar também `controller_frequency` pra 5-10 Hz pra evitar comandos discretos demais.

### 2. Frequência do controller

```yaml
controller_server:
  ros__parameters:
    controller_frequency: 3.0   # Hz - default Nav2 é 20Hz
```

Aqui está em 3.0 porque `/scan` é só 7Hz. Pode aumentar pra 5-10 Hz com segurança.

### 3. Costmaps — passabilidade

```yaml
local_costmap:
  ros__parameters:
    inflation_layer:
      inflation_radius: 0.25       # metros - "buffer" ao redor de obstáculos
      cost_scaling_factor: 2.5     # gradiente do custo (maior = gradiente mais íngreme)
    voxel_layer:
      obstacle_max_range: 3.0      # metros - até onde marcar obstáculo
      raytrace_max_range: 3.5      # metros - até onde "limpar" células livres (deve ser >= obstacle_max_range)
      mark_threshold: 2            # # mínimo de scans pra marcar obstáculo (anti-fantasma)
```

**Como ajustar pra passar corredor estreito:**
- Reduzir `inflation_radius` de `0.25` pra `0.20` ou `0.15` (perigoso — robô pode raspar)
- Considerar reduzir `cost_scaling_factor` (gradiente mais suave deixa robô passar mais perto)

**Como reduzir fantasmas no costmap:**
- Aumentar `mark_threshold` de `2` pra `3` (só marca obstáculo após 3 detecções verticalmente)
- Reduzir `obstacle_max_range` (menos chance de marcar ruído distante)

### 4. Footprint do Go2

```yaml
footprint: "[ [0.360, 0.200], [0.360, -0.200], [-0.450, -0.200], [-0.450, 0.200] ]"
```

Retângulo 0.81m × 0.4m. Se o Go2 tiver acessórios (lidar extra, antenas) que aumentam dimensão, ajustar aqui.

### 5. Tolerâncias

```yaml
controller_server:
  ros__parameters:
    transform_tolerance: 0.5      # se TF map->odom tem latency, aumenta isso

global_costmap:
  ros__parameters:
    transform_tolerance: 0.2
    update_frequency: 1.0
    publish_frequency: 1.0
```

**Se aumentar velocidade do robô**, aumenta `controller_server.transform_tolerance` pra `0.8-1.0` (TF lookup pode ficar atrasado).

### 6. Goal checker (tolerância pra "chegou")

```yaml
goal_checker:
  plugin: "nav2_controller::SimpleGoalChecker"
  xy_goal_tolerance: 0.25     # metros - quão perto do goal precisa estar
  yaw_goal_tolerance: 0.25    # rad - quão alinhado precisa estar
  stateful: True
```

**Pra goals mais "preguiçosos" (chega mais rápido sem precisar precisão)**: aumenta tolerâncias pra `0.5` / `0.5`.

**Pra goals precisos (alinhamento exato)**: reduz pra `0.10` / `0.10`.

### 7. AMCL (localização)

```yaml
amcl:
  ros__parameters:
    max_particles: 2000      # # de partículas (mais = mais lento, mais robusto)
    min_particles: 500
    update_min_a: 0.2        # rad - atualiza filtro a cada 0.2 rad de rotação
    update_min_d: 0.25       # m - ou 25cm de translação
    transform_tolerance: 1.0
```

**Convergência mais rápida**: reduzir `update_min_a` e `update_min_d`, aumentar `max_particles` (custo CPU maior).

### 8. Plugins (avançado)

```yaml
controller_server:
  ros__parameters:
    controller_plugins: ["FollowPath"]
    FollowPath:
      plugin: "dwb_core::DWBLocalPlanner"  # Foxy default
```

Outras opções: `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController` (mais simples, mas Foxy não tem todas as variantes do Humble).

```yaml
planner_server:
  ros__parameters:
    GridBased:
      plugin: "nav2_navfn_planner/NavfnPlanner"  # Foxy estável
      tolerance: 0.5
      use_astar: false
      allow_unknown: true
```

Pode trocar `use_astar: false` por `true` pra usar A* em vez de Dijkstra (mais rápido em mapas grandes).

---

## Comandos de emergência

### Robô fora de controle
```bash
docker exec dev_nav2 bash -c "pkill -15 -f 'controller_server' 2>/dev/null"
```

### Tudo fora de controle
```bash
# Mata Nav2
docker exec dev_nav2 bash -c "pkill -15 -f \
  'nav2_|lifecycle_manager|controller_server|planner_server|recoveries_server|bt_navigator|waypoint_follower|map_server|amcl' 2>/dev/null"

# Mata pipeline (driver com SIGTERM, espera 60s pra WebRTC expirar)
docker exec dev_nav2 bash -c "pkill -15 -f \
  'go2_driver|voxel_decoder|pointcloud_to_laser|slam_toolbox|static_transform' 2>/dev/null"
sleep 60
```

### Robô não responde após sessão WebRTC stale
```bash
# Verifica se driver morreu corretamente (sem SIGKILL)
# Se sim, espera 60s e re-sobe pipeline
# Se SIGKILL foi usado por engano, robô precisa ser reiniciado fisicamente
```

### RViz travou
```bash
# No host, no terminal do RViz:
Ctrl+C
# Se não responder:
killall rviz2
# Reabre com software rendering
docker exec -it dev_nav2 bash -c "source /env_ros2.sh && export LIBGL_ALWAYS_SOFTWARE=1 && rviz2"
```

---

## Resumo dos 10 problemas que enfrentamos e soluções

| # | Problema | Causa raiz | Solução |
|---|----------|------------|---------|
| 1 | `Failed to complete encrypted handshake` | App Unitree aberto OU sessão WebRTC stale (SIGKILL anterior) | Fechar app, SIGTERM driver + 60s wait |
| 2 | Pipeline duplica (20 procs, /scan ~14Hz) | `docker exec -d` sem matar anterior | Verificar `ps \| wc -l` antes de cada `-d` |
| 3 | TF map→odom oscila | slam_toolbox + AMCL ambos publicando | Matar slam_toolbox antes de subir Nav2 |
| 4 | Mapa não aparece no RViz | Durability `Volatile` em vez de `Transient Local` | Configurar Durability no display Map |
| 5 | Mapa Width=0 mesmo com Transient Local | CycloneDDS Foxy late-joiner não recebe latched | Forçar republish: `lifecycle set deactivate; activate` |
| 6 | Erro shader `active samplers with a different type` | Múltiplos Map displays no RViz Foxy | `LIBGL_ALWAYS_SOFTWARE=1` |
| 7 | `/scan` invisível no RViz | QoS Reliable em vez de Best Effort | Configurar Reliability no display LaserScan |
| 8 | `yaml.parser.ParserError` em `topic pub /initialpose` | Escape de aspas no docker exec | YAML em arquivo, lido com `cat` |
| 9 | Particle cloud não converge | Robô parado | Movimento (primeiro Goal) faz convergir |
| 10 | Robô trava em corredor estreito | `inflation_radius` 0.55 muito conservador | Reduzir pra 0.25 (atual) |

---

## Arquitetura — Resumo Técnico

### Stack
- **Hardware**: Unitree Go2 EDU (quadruped) com LiDAR L1, IMU, motors
- **Comunicação robô-host**: WebRTC sobre rede 192.168.123.x
- **Container**: Docker, imagem `mirandametri/unitree-go2-slam:cpp_concurrency_fix`
- **OS no container**: Ubuntu 20.04
- **ROS**: ROS 2 Foxy
- **DDS**: CycloneDDS (`rmw_cyclonedds_cpp`), DOMAIN_ID=42
- **SLAM**: `slam_toolbox` (online async)
- **Localização**: AMCL (Adaptive Monte Carlo Localization)
- **Navegação**: Nav2 (suite Foxy-compatible)

### Pipeline de dados (mapeamento)
```
Robô Go2                          Container dev_nav2
─────────                         ───────────────────
LiDAR L1 ──[WebRTC]──→ /utlidar/voxel_map_compressed (BEST_EFFORT)
                                          │
                                          ▼
                              voxel_decoder_cpp (WASM-based)
                                          │
                                          ▼
                                    /point_cloud2 (BEST_EFFORT, 7.7 Hz)
                                          │
                                          ▼
                              pointcloud_to_laserscan (concurrency=4)
                                          │
                                          ▼
                                    /scan (BEST_EFFORT, 7.5 Hz, frame_id=base_link)
                                          │
                                          ▼
                                  slam_toolbox async
                                          │
                                          ▼
                                    /map (RELIABLE+TRANSIENT_LOCAL, 0.2 Hz)
                                    TF map → odom

IMU + motors ──[WebRTC]──→ go2_driver_node ──→ /odom (18.7 Hz)
                                                TF odom → base_link

static_transform_publisher ──→ TF base_link → utlidar_lidar
```

### Pipeline de dados (navegação autônoma)
```
RViz (host) ─────[2D Goal Pose]─────→ /goal_pose
                                          │
                                          ▼
                                    bt_navigator (BT XML)
                                          │
                                          ▼
                                    planner_server (NavfnPlanner)
                                    ├── lê /map (do map_server)
                                    ├── lê TF map → base_link
                                    └── publica /plan
                                          │
                                          ▼
                                    controller_server (DWBLocalPlanner)
                                    ├── lê /scan (sensor)
                                    ├── lê /odom
                                    └── publica /cmd_vel ──[remap]──→ /cmd_vel_out
                                                                            │
go2_driver_node ←──[WebRTC]──── /cmd_vel_out ◄───────────────────────────────┘
        │
        ▼
   Robô Go2 EDU se move
```

### Componentes Nav2 ativos (lifecycle managed)
| Nó | Função |
|----|--------|
| `map_server` | Serve o mapa estático no `/map` (Transient_Local latched) |
| `amcl` | Localiza o robô no mapa, publica TF `map → odom` |
| `controller_server` | Segue o path planejado, publica `/cmd_vel_out` |
| `planner_server` | Calcula path global do robô até o goal |
| `recoveries_server` | Comportamentos de recuperação (Spin, BackUp, Wait) |
| `bt_navigator` | Behavior Tree que orquestra planner+controller+recoveries |
| `waypoint_follower` | Navegação multi-waypoint (não usado neste teste) |
| `lifecycle_manager_localization` | Gerencia lifecycle de map_server + amcl |
| `lifecycle_manager_navigation` | Gerencia lifecycle dos outros nós |

### Decisões arquiteturais herdadas
| Decisão | Valor | Razão |
|---------|-------|-------|
| Tipo de modelo | `differential` (string Foxy) | Go2 max_vel_y=0 (não anda lateralmente em modo Nav2) |
| Planner | `NavfnPlanner` (Dijkstra) | Battle-tested no Foxy, alternativas têm bugs |
| Controller | `DWBLocalPlanner` | Dynamic Window Approach, padrão Foxy |
| Recoveries | `Spin`, `BackUp`, `Wait` | Foxy naming (Humble seria diferente) |
| BT XML | `navigate_w_replanning_and_recovery.xml` | Default Foxy |
| Topic remap | `cmd_vel` → `cmd_vel_out` | Driver consome `/cmd_vel_out` |
| max_vel_x | 0.3 m/s | Conservador pra teste — pode aumentar pra 0.5-0.7 |
| max_vel_theta | 0.5 rad/s | Conservador |
| Footprint | `[[0.36,0.2],[0.36,-0.2],[-0.45,-0.2],[-0.45,0.2]]` | Retângulo Go2 EDU |
| frame_id /scan | `base_link` | Compatível com AMCL (validado) |
| controller_frequency | 3.0 Hz | Limitado por /scan a 7Hz |

### Bugs conhecidos do stack (com workarounds testados)
| # | Bug | Componente | Workaround |
|---|-----|------------|------------|
| 1 | SIGKILL no driver deixa sessão WebRTC stale | go2_driver_node | SIGTERM + 60s wait |
| 2 | Múltiplos displays Map quebram shader OpenGL | RViz Foxy | `LIBGL_ALWAYS_SOFTWARE=1` |
| 3 | Late-joiner não recebe TRANSIENT_LOCAL latched | CycloneDDS Foxy | Force republish via deactivate→activate |
| 4 | YAML inline com docker exec quebra | bash escape rules | YAML em arquivo + `cat` |
| 5 | SLAM toolbox + AMCL conflitam em TF | Conflict de ownership | Matar slam antes de subir Nav2 |

### Métricas baseline (validadas)
| Métrica | Valor |
|---------|-------|
| `/scan` Hz | 7.5 (range aceitável: 7.0-7.6) |
| `/point_cloud2` Hz | 7.7 |
| `/odom` Hz | 18.7 |
| TF map→odom (X, Y) | < 0.1 (próximo de 0) |
| TF map→odom (Z) | -0.378 (offset conhecido do static TF) |
| Drops sanity filter | 0 |
| Concurrency slicer | 4 |

### Fluxo de inicialização (ordenado)
1. Container `dev_nav2` Up
2. Pipeline SLAM (driver + decoder + static_tf + slicer + slam_toolbox) — 10 procs
3. Validação 9 checks
4. Mapeamento manual via RViz + caminhada
5. Save mapa via 2 services do slam_toolbox (PGM/YAML + posegraph)
6. Kill slam_toolbox — 8 procs
7. Subir Nav2 (9 nós lifecycle managed) — 11 procs total
8. Bootstrap AMCL via `/initialpose` (YAML em arquivo)
9. RViz com `LIBGL_ALWAYS_SOFTWARE=1`, displays UM por vez (Map → LaserScan → PoseArray)
10. Refinar pose com 2D Pose Estimate
11. 2D Goal Pose → autonomous navigation
