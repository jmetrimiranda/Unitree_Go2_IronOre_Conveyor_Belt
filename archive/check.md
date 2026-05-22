# Go2 EDU — Checklist de Validação + Etapa 2 (Mapa) + Etapa 3+ (Nav2)

> Instruções para Claude Code CLI executar validação, criar mapa do zero,
> salvá-lo e então prosseguir autonomamente para Autonomous Navigation.

---

## CONTEXTO DO PROJETO

- **Robô**: Unitree Go2 EDU, LiDAR L1, IP `192.168.123.161`, via WebRTC
- **Host**: jorgemetri-H110, interface `enp1s0`
- **Container**: `dev_nav2` (recriado do zero, imagem `cpp_concurrency_fix`)
- **ROS2**: Foxy, RMW `rmw_cyclonedds_cpp`, `ROS_DOMAIN_ID=42`
- **Setup bash**: `source /env_ros2.sh && export LD_LIBRARY_PATH=/opt/wasmtime/lib:$LD_LIBRARY_PATH`
- **Script principal**: `/go2_webrtc_ws/slam_pipeline_v2.sh cpp`
- **Script hz**: `/tmp/hz_measure.py` (usa QoS Best Effort)
- **SSH robô (raro)**: `ssh unitree@192.168.123.18` senha `123`

## FIXES JÁ APLICADOS (não reverter)

1. `slam_pipeline_v2.sh:99` — remap `/point_cloud2:=/point_cloud2_driver_dead` no driver
2. `voxel_decoder_node.cpp:~420` — `cloud_msg->header.frame_id = msg->frame_id`
3. `voxel_decoder_node.cpp` — sanity filter que descarta frames com `|x| > 1000` ou `nan/inf`
4. `slam_pipeline_v2.sh:158` — `pointcloud_to_laserscan` com `concurrency_level:=4`

## OBJETIVO DESTA SESSÃO

1. **Validação** do pipeline (antes de qualquer teste físico)
2. **Novo mapa do zero** (descartar `mapa_nav2_v1` antigo)
3. **Salvar mapa** como `mapa_final` + commit Docker `map-complete`
4. **Autonomous Navigation** — Etapas 3, 4, 5 (após mapa pronto)

---

## ETAPA 0 — VALIDAÇÃO DO ESTADO ATUAL

**ANTES DE QUALQUER TESTE FÍSICO**, execute validações em ordem.
Se qualquer passo falhar, **pare e diagnostique** antes de prosseguir.

### 0.1 — Container está rodando?

```bash
docker ps | grep dev_nav2
```

**✅ Esperado:**
```
<CONTAINER_ID>   mirandametri/unitree-go2-slam:cpp_concurrency_fix   ...   Up X minutes   dev_nav2
```

**❌ Se não aparecer nada:**
```bash
# Recriar container
docker run -it -d --name dev_nav2 \
    --network host --privileged \
    --restart unless-stopped \
    mirandametri/unitree-go2-slam:cpp_concurrency_fix \
    tail -f /dev/null

# Confirmar
docker ps | grep dev_nav2
```

**❌ Se aparecer outra imagem que não `cpp_concurrency_fix`:**
```bash
docker stop dev_nav2
docker rm dev_nav2
# Repetir o docker run acima
```

### 0.2 — Script tem o fix de concurrency?

```bash
docker exec dev_nav2 grep -n "concurrency_level" /go2_webrtc_ws/slam_pipeline_v2.sh
```

**✅ Esperado:**
```
158:    -p concurrency_level:=4 \
```

**❌ Se vier `:=1` ou não retornar nada:**
```bash
# A imagem está errada, ou o script foi corrompido
docker exec dev_nav2 bash -c "sed -i 's/-p concurrency_level:=1/-p concurrency_level:=4/' /go2_webrtc_ws/slam_pipeline_v2.sh"

# Re-verifica
docker exec dev_nav2 grep -n "concurrency_level" /go2_webrtc_ws/slam_pipeline_v2.sh
```

### 0.3 — Sanity filter está no decoder?

```bash
docker exec dev_nav2 grep -n "Dropping frame" /go2_webrtc_ws/src/voxel_decoder_cpp/src/voxel_decoder_node.cpp
```

**✅ Esperado:** pelo menos 1 linha com "Dropping frame" na função de publish do cloud.

**❌ Se não aparecer:** o código fonte do container foi corrompido. Parar e reportar ao usuário — rebuildar seria trabalho perdido.

### 0.4 — Limpeza de processos

```bash
docker exec dev_nav2 bash -c "pkill -15 -f 'go2_driver|voxel_decoder|pointcloud_to_laser|slam_toolbox|static_transform|slam_pipeline' 2>/dev/null; sleep 5"

# Confirma limpo (ignora defunct = zombies)
docker exec dev_nav2 pgrep -af 'go2_driver|voxel_decoder|slam_toolbox|static_transform|pointcloud_to_laser' | grep -v defunct || echo "LIMPO"
```

**✅ Esperado:** `LIMPO` ou só processos defunct.

**❌ Se processos vivos persistirem após SIGTERM:**
```bash
# Escalar para SIGKILL
docker exec dev_nav2 bash -c "pkill -9 -f 'go2_driver|voxel_decoder|pointcloud_to_laser|slam_toolbox|static_transform' 2>/dev/null; sleep 3"
docker exec dev_nav2 pgrep -af 'go2_driver|voxel_decoder|slam_toolbox' | grep -v defunct || echo "LIMPO"
```

**❌ Se nem SIGKILL limpa (zombies indestrutíveis):**
```bash
# Recriar container (todos os fixes estão na imagem)
docker stop dev_nav2 && docker rm dev_nav2
docker run -it -d --name dev_nav2 --network host --privileged --restart unless-stopped \
    mirandametri/unitree-go2-slam:cpp_concurrency_fix tail -f /dev/null
```

### 0.5 — Sessão WebRTC do robô limpa?

Se houve SIGKILL do driver em sessão anterior, o robô pode ter sessão órfã.

```bash
echo "Aguardando 60s pra sessão WebRTC expirar no robô..."
sleep 60
```

**⚠️ Não pular este passo se houve qualquer kill/restart recente.**

### 0.6 — Subir pipeline limpo

```bash
# Limpa log antigo
docker exec dev_nav2 bash -c "rm -f /tmp/pipeline.log"

# Sobe pipeline em background
docker exec -d dev_nav2 bash -c "source /env_ros2.sh && export LD_LIBRARY_PATH=/opt/wasmtime/lib:\$LD_LIBRARY_PATH && bash /go2_webrtc_ws/slam_pipeline_v2.sh cpp > /tmp/pipeline.log 2>&1"

# Aguarda estabilização
echo "Aguardando 30s pro pipeline estabilizar..."
sleep 30
```

### 0.7 — Driver validado pelo robô?

```bash
docker exec dev_nav2 grep -E "validated and ready|Failed to complete" /tmp/pipeline.log | tail -5
```

**✅ Esperado:**
```
[INFO] [...] [go2_driver_node]: Robot 0 validated and ready
```

**❌ Se aparecer "Failed to complete encrypted handshake":**
- Sessão WebRTC órfã no robô
- Solução: aguardar mais 60s, matar pipeline e re-subir
```bash
docker exec dev_nav2 bash -c "pkill -15 -f 'go2_driver|voxel_decoder|pointcloud_to_laser|slam_toolbox|static_transform' 2>/dev/null; sleep 5"
sleep 60
docker exec dev_nav2 bash -c "rm -f /tmp/pipeline.log"
docker exec -d dev_nav2 bash -c "source /env_ros2.sh && export LD_LIBRARY_PATH=/opt/wasmtime/lib:\$LD_LIBRARY_PATH && bash /go2_webrtc_ws/slam_pipeline_v2.sh cpp > /tmp/pipeline.log 2>&1"
sleep 30
docker exec dev_nav2 grep "validated and ready" /tmp/pipeline.log | tail -1
```

**❌ Se após 2 tentativas o driver não validar:**
- Pedir ao usuário para **reiniciar a conexão no app Unitree** (Device → disconnect/reconnect)
- Ou desligar/religar Wi-Fi do robô
- Não prosseguir sem "validated and ready"

### 0.8 — Processos esperados rodando?

```bash
docker exec dev_nav2 pgrep -af 'go2_driver|voxel_decoder|slam_toolbox|static_transform|pointcloud_to_laser' | grep -v defunct
```

**✅ Esperado:** **10 processos** (5 nós × 2: wrapper `ros2 run` + processo real):
- `go2_driver_node` (2 linhas: wrapper + real)
- `voxel_decoder_node` (2 linhas)
- `static_transform_publisher` (2 linhas)
- `pointcloud_to_laserscan_node` (2 linhas)
- `async_slam_toolbox_node` (2 linhas)

**⚠️ IMPORTANTE**: contar **pares** (wrapper + real). Se vier 20 processos = pipeline duplicado → voltar ao 0.4.

### 0.9 — Taxas de publicação saudáveis?

```bash
echo "=== /scan hz (esperado 7.0-7.6) ==="
docker exec dev_nav2 bash -c "source /env_ros2.sh && python3 /tmp/hz_measure.py /scan sensor_msgs/msg/LaserScan 15 2>&1 | grep -E '/scan:'"

echo ""
echo "=== /point_cloud2 hz (esperado 7.5-7.7) ==="
docker exec dev_nav2 bash -c "source /env_ros2.sh && python3 /tmp/hz_measure.py /point_cloud2 sensor_msgs/msg/PointCloud2 10 2>&1 | grep -E '/point_cloud2:'"

echo ""
echo "=== /odom hz (esperado ~18) ==="
docker exec dev_nav2 bash -c "source /env_ros2.sh && python3 /tmp/hz_measure.py /odom nav_msgs/msg/Odometry 10 2>&1 | grep -E '/odom:'"

echo ""
echo "=== TF map→odom (X, Y próximos de 0) ==="
docker exec dev_nav2 bash -c "source /env_ros2.sh && timeout 3 ros2 run tf2_ros tf2_echo map odom 2>&1 | grep 'Translation' | head -2"
```

**✅ Critérios:**
| Métrica | Saudável | Duplicado | Gargalo |
|---|---|---|---|
| `/scan` | 7.0-7.6 Hz | 14+ Hz | <5 Hz |
| `/point_cloud2` | 7.5-7.7 Hz | 14+ Hz | <5 Hz |
| `/odom` | ~18 Hz | ~36 Hz | <10 Hz |
| TF X, Y | `[-0.01, 0.01]` | — | valores grandes |

**❌ Se `/scan` < 5 Hz:**
- Gargalo no slicer — confirmar `concurrency_level=4` rodando:
```bash
docker exec dev_nav2 pgrep -af 'pointcloud_to_laserscan' | grep 'concurrency_level'
```
Se não aparecer `concurrency_level:=4` na linha, o script não carregou o fix. Verificar 0.2.

**❌ Se taxas dobradas (~14 Hz):**
- Pipeline duplicado — voltar para 0.4 e recriar container.

**❌ Se TF com X/Y > 0.5:**
- Decoder cuspindo lixo — verificar logs:
```bash
docker exec dev_nav2 grep -c "Dropping frame" /tmp/pipeline.log
```
Se 0 drops mas TF ruim, problema novo — parar e reportar.

### 0.10 — Checklist final antes de prosseguir

Todos estes itens devem ser **✅** antes de iniciar caminhada:

- [ ] Container `dev_nav2` rodando com imagem `cpp_concurrency_fix`
- [ ] Script tem `concurrency_level:=4` na linha 158
- [ ] Sanity filter presente no `voxel_decoder_node.cpp`
- [ ] Zero processos orfãos antes do start
- [ ] Driver validado (`Robot 0 validated and ready`)
- [ ] 10 processos do pipeline rodando (5 pares)
- [ ] `/scan` entre 7.0-7.6 Hz
- [ ] `/point_cloud2` entre 7.5-7.7 Hz
- [ ] `/odom` ~18 Hz
- [ ] TF map→odom com X, Y próximos de zero

**Se qualquer item falhar: PARAR e reportar antes de pedir caminhada ao usuário.**

---

## ETAPA 1 — NOVO MAPA DO ZERO

O usuário quer **descartar** o `mapa_nav2_v1` anterior e mapear do zero.

### 1.1 — Backup do mapa antigo (safety)

```bash
# Mover antigo para pasta de backup em vez de deletar
docker exec dev_nav2 bash -c "mkdir -p /go2_webrtc_ws/maps/backup && mv /go2_webrtc_ws/maps/mapa_nav2_v1.* /go2_webrtc_ws/maps/backup/ 2>/dev/null || true"
docker exec dev_nav2 ls /go2_webrtc_ws/maps/
docker exec dev_nav2 ls /go2_webrtc_ws/maps/backup/
```

### 1.2 — Reset do slam_toolbox (começar mapa limpo)

O slam_toolbox mantém estado entre scans. Para começar mapa do zero, é mais seguro **reiniciar o pipeline**. Já está limpo após Etapa 0, mas garantir:

```bash
# Se pipeline já está rodando, slam_toolbox está com estado zerado (container novo)
# Verificar que /map não tem nada anterior:
docker exec dev_nav2 bash -c "source /env_ros2.sh && timeout 5 ros2 topic echo /map_metadata --once 2>&1 | grep -E 'width|height|resolution'"
```

Dimensões devem refletir mapa novo crescendo (inicialmente pequeno, cresce com caminhada).

### 1.3 — Pedir confirmação do usuário antes da caminhada

**SEMPRE pedir explicitamente antes de iniciar mapeamento:**

```
Antes de começar a caminhada, preciso confirmar:

1. BATERIA do Go2 — quanto está? (ideal: ≥50%)
2. ESPAÇO físico — tamanho da área que você vai mapear?
   Recomendado: pelo menos 4×4m para mapa útil para Nav2.
3. POSIÇÃO INICIAL do robô:
   - Em pé, estável
   - Em área aberta (≥1m de paredes)
   - Frente apontada para onde você vai começar a andar
4. RViz aberto com:
   - Fixed Frame: map
   - Map topic: /map (Durability: Volatile)
   - LaserScan topic: /scan (Reliability: Best Effort)
5. OBSTÁCULOS removidos do trajeto planejado.

Me confirma cada item. Quando TODOS OK, respondo "GO" e você inicia.
```

### 1.4 — Durante a caminhada (monitoramento paralelo)

Enquanto o usuário anda, executar (em background, não bloqueante):

```bash
# Monitora /scan hz + drops do filter + tamanho do mapa a cada 30s
docker exec dev_nav2 bash -c '
for i in 1 2 3 4 5 6; do
  echo "=== Amostra $i (t=${i}0s) ==="
  timeout 10 python3 /tmp/hz_measure.py /scan sensor_msgs/msg/LaserScan 8 2>&1 | grep "/scan:"
  echo "Drops acumulados:"
  grep -c "Dropping frame" /tmp/pipeline.log
  echo "Tamanho mapa:"
  timeout 3 ros2 topic echo /map_metadata --once 2>&1 | grep -E "width|height" | head -2
  sleep 20
done
' &
MONITOR_PID=$!
```

### 1.5 — Usuário caminha ~3-4 minutos

Padrão de caminhada recomendado:
- Velocidade: ~0.3 m/s (devagar)
- Formato: quadrado/retângulo
- **Fechar loop**: voltar ao ponto inicial (triggera loop closure)
- Pausa 2s antes de cada curva
- Evitar movimentos bruscos

Aguardar comando "parei" do usuário.

### 1.6 — Salvar mapa via service call (confiável)

Depois que o usuário avisar "parei":

```bash
# NÃO matar slam_toolbox — ele precisa estar vivo para os services

# 1. Salva mapa como pgm + yaml (para Nav2)
docker exec dev_nav2 bash -c 'source /env_ros2.sh && ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: {data: \"/go2_webrtc_ws/maps/mapa_final\"}}"'

# 2. Serialize (backup para continuar mapeando depois se precisar)
docker exec dev_nav2 bash -c 'source /env_ros2.sh && ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: \"/go2_webrtc_ws/maps/mapa_final\"}"'

# 3. Confirma que arquivos foram criados
docker exec dev_nav2 ls -la /go2_webrtc_ws/maps/
```

**✅ Esperado:** 4 arquivos `mapa_final.yaml`, `.pgm`, `.posegraph`, `.data`.

### 1.7 — Validação do mapa criado

```bash
# Dimensões
docker exec dev_nav2 cat /go2_webrtc_ws/maps/mapa_final.yaml

# Tamanho do pgm (proxy para área coberta)
docker exec dev_nav2 ls -l /go2_webrtc_ws/maps/mapa_final.pgm

# Drops acumulados durante caminhada
docker exec dev_nav2 grep -c "Dropping frame" /tmp/pipeline.log

# TF final
docker exec dev_nav2 bash -c "source /env_ros2.sh && timeout 3 ros2 run tf2_ros tf2_echo map odom 2>&1 | grep 'Translation' | head -2"
```

### 1.8 — Commit Docker do mapa

```bash
docker commit dev_nav2 mirandametri/unitree-go2-slam:map-complete
docker images mirandametri/unitree-go2-slam | head -5

# Push em background (não bloqueia)
docker push mirandametri/unitree-go2-slam:map-complete &
echo "Push rodando em background (PID $!)"
```

### 1.9 — Reportar ao usuário

Antes de prosseguir para Etapa 2 (Nav2), reportar:
- Dimensões do mapa (em metros)
- Drops totais do sanity filter
- TF final X/Y/Z
- Confirmação do commit `map-complete`
- Pergunta: **"Posso prosseguir automaticamente com Autonomous Navigation (Etapas 2-5) ou você quer revisar o mapa no RViz primeiro?"**

**Se usuário confirmar** → prosseguir para Etapa 2.
**Se usuário não responder** → aguardar. NÃO iniciar Nav2 sem confirmação.

---

## ETAPA 2 — BRIDGE /cmd_vel (OFFLINE)

Investigação só de código — não requer bateria do robô. Pode executar imediatamente após mapa salvo, em paralelo com validação do usuário.

### 2.1 — Descobrir qual topic o go2_driver consome

```bash
docker exec dev_nav2 bash -c "grep -rn 'cmd_vel' /go2_webrtc_ws/src/go2_ros2_sdk/go2_robot_sdk/ 2>/dev/null | grep -v __pycache__ | head -20"
```

Identificar:
- Nome do topic subscrito pelo driver
- Tipo da mensagem (Twist? WebRtcReq?)
- Como ele repassa o comando para o robô via WebRTC

### 2.2 — Verificar se existe twist_mux ou outro bridge

```bash
docker exec dev_nav2 bash -c "find /go2_webrtc_ws -name 'twist_mux*' 2>/dev/null"
docker exec dev_nav2 bash -c "source /env_ros2.sh && ros2 pkg list | grep -E 'twist_mux|teleop'"
```

Se `twist_mux` existe → já tem bridge pronto. Se não existe → Nav2 publica direto em `/cmd_vel` e driver consome.

### 2.3 — Documentar achados em `/tmp/cmd_vel_notes.md`

```bash
docker exec dev_nav2 bash -c "cat > /tmp/cmd_vel_notes.md << 'EOF'
# Bridge /cmd_vel — Análise

## Topic consumido pelo driver
<NOME>

## Tipo da mensagem
<TIPO>

## Caminho do comando
Twist → <...> → WebRTC API → Robô

## Packages existentes
- twist_mux: <SIM/NAO>
- teleop_twist_joy: <SIM/NAO>

## Configuração necessária para Nav2
<CONCLUSÃO>
EOF"
```

---

## ETAPA 3 — Nav2 LAUNCH MINIMAL (OFFLINE)

Criar `/go2_webrtc_ws/launch/nav2_minimal.launch.py` com os nós essenciais do Nav2 para Foxy.

### 3.1 — Verificar pacotes Nav2 instalados

```bash
docker exec dev_nav2 bash -c "source /env_ros2.sh && ros2 pkg list | grep nav2"
```

**Esperado no Foxy:**
- `nav2_amcl`, `nav2_bt_navigator`, `nav2_controller`, `nav2_planner`
- `nav2_behaviors`, `nav2_lifecycle_manager`, `nav2_map_server`
- `nav2_bringup`, `nav2_common`

Se faltarem pacotes → parar e reportar (provavelmente precisa `apt install ros-foxy-navigation2`).

### 3.2 — Criar arquivo de params Nav2

Criar `/go2_webrtc_ws/config/nav2_params.yaml` adaptado para Go2 (baseado no repo oficial em `~/Desktop/git_repositories/go2_ros2_sdk/go2_robot_sdk/config/nav2_params.yaml` do host, se disponível).

Params conservadores para quadrúpede:
```yaml
controller_server:
  ros__parameters:
    controller_frequency: 3.0
    # Robot footprint (aproximado Go2): 0.7m length × 0.3m width
    robot_radius: 0.35  # circunscrito

planner_server:
  ros__parameters:
    expected_planner_frequency: 1.0

# AMCL para localização
amcl:
  ros__parameters:
    min_particles: 200
    max_particles: 2000
    laser_max_range: 12.0
```

### 3.3 — Criar launch file minimal

Nós essenciais:
1. `map_server` (carrega `mapa_final.yaml`)
2. `amcl` (localização)
3. `planner_server`
4. `controller_server`
5. `bt_navigator`
6. `behavior_server`
7. `lifecycle_manager`

**CUIDADO com bt_navigator no Foxy:**
- BT XML antigo pode ter nós removidos no Humble
- Usar default do Foxy: `$(find-pkg-share nav2_bt_navigator)/behavior_trees/navigate_w_replanning_and_recovery.xml`
- Se der "nullptr error" → substituir por `navigate_to_pose_w_replanning_and_recovery.xml`

### 3.4 — Validar launch sem rodar

```bash
docker exec dev_nav2 bash -c "source /env_ros2.sh && source /go2_webrtc_ws/install/setup.bash 2>/dev/null; python3 -c 'from launch import LaunchDescription; exec(open(\"/go2_webrtc_ws/launch/nav2_minimal.launch.py\").read())'"
```

Se erro de sintaxe → corrigir antes de tentar rodar.

---

## ETAPA 4 — TESTE DE NAVEGAÇÃO AUTÔNOMA (COM USUÁRIO)

**BLOQUEIA esperando autorização do usuário.** NUNCA iniciar movimento do robô sem:
1. Usuário explicitamente autorizou o teste
2. Usuário está fisicamente perto do robô pronto para pegar
3. Espaço livre e seguro no trajeto

### 4.1 — Preparação

```bash
# Pipeline SLAM continua rodando (não matar)
# map_server carrega mapa_final.yaml automaticamente via launch

# Subir Nav2 em terminal separado
docker exec -d dev_nav2 bash -c "source /env_ros2.sh && ros2 launch /go2_webrtc_ws/launch/nav2_minimal.launch.py map:=/go2_webrtc_ws/maps/mapa_final.yaml > /tmp/nav2.log 2>&1"

sleep 15

# Verifica lifecycle
docker exec dev_nav2 bash -c "source /env_ros2.sh && ros2 lifecycle get /amcl && ros2 lifecycle get /planner_server && ros2 lifecycle get /controller_server"
```

**✅ Todos devem estar em `active`.**

### 4.2 — Pedir ação do usuário

```
Nav2 está rodando. Próximos passos MANUAIS no RViz:

1. Adicione painel "Nav2" no RViz (se não estiver)
2. Clique em "2D Pose Estimate" e marque a posição atual do robô no mapa
   (arraste para indicar direção)
3. Verifique costmaps aparecendo (local + global)
4. Para primeiro teste: clique "Nav2 Goal" e marque um ponto
   A 1-2 metros em LINHA RETA do robô (sem obstáculos)
5. Você DEVE estar pronto para pegar o robô se ele se mover
   de forma errada

Me confirme quando estiver pronto, e eu monitoro o movimento.
```

### 4.3 — Monitorar primeiro movimento

```bash
# Monitorar /cmd_vel (o que Nav2 está pedindo)
docker exec dev_nav2 bash -c "source /env_ros2.sh && timeout 30 ros2 topic echo /cmd_vel"
```

Se aparecer Twist > 0 mas robô não move → problema no bridge.
Se robô move → **SUCESSO!**

### 4.4 — Commit final

Quando primeira navegação autônoma funcionar:

```bash
docker commit dev_nav2 mirandametri/unitree-go2-slam:nav2-working
docker push mirandametri/unitree-go2-slam:nav2-working
```

---

## PROTOCOLO DE COMUNICAÇÃO

### O que executa automaticamente (sem perguntar):

- Toda a Etapa 0 (validações)
- Etapa 2 (investigação `/cmd_vel`)
- Etapa 3 (criar launch + params)
- Docker commits intermediários
- Leitura de arquivos
- Mover mapa antigo para backup

### O que pede autorização explícita do usuário:

- Iniciar caminhada (Etapa 1.3) — usuário precisa andar
- Salvar mapa (Etapa 1.6) — só após "parei"
- Executar `/cmd_vel` de teste (Etapa 4) — robô vai se mover
- Docker push final — opcional, confirmar

### Se algo der errado:

1. **PARAR imediatamente**
2. Reportar o erro exato
3. Sugerir 2-3 alternativas com trade-offs
4. Aguardar decisão do usuário
5. NÃO tentar "consertar criativamente" sem autorização

### Se o contexto ficar baixo:

1. Completar etapa atual
2. Salvar tudo (commit + push)
3. Atualizar `/home/jorgemetri/unitree_go2_edu/tasks.md` com estado
4. Reportar: "Contexto baixo, paramos na Etapa X, retomar com prompt Y"

---

## ESTADO INICIAL ESPERADO DESTE DOCUMENTO

Ao iniciar execução deste checklist:
- Container `dev_nav2` recriado com `cpp_concurrency_fix`
- Pipeline validado com `/scan` ~7 Hz
- Mapa antigo `mapa_nav2_v1` pode ou não existir
- Usuário fisicamente presente para caminhada

## ESTADO FINAL ESPERADO

Ao terminar execução bem-sucedida:
- Mapa novo salvo em `/go2_webrtc_ws/maps/mapa_final.*`
- Commit `map-complete` no Docker Hub
- Nav2 launch criado e validado
- Robô completou pelo menos 1 navegação autônoma
- Commit `nav2-working` no Docker Hub
- `tasks.md` atualizado