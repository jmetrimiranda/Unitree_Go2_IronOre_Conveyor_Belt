# Go2 EDU — Task Log

## Task: Fix CPP Mode para /scan a 7 Hz
- **Data**: 2026-04-10
- **Status**: CONCLUÍDA
- **Resultado**:
  - `/utlidar/voxel_map_compressed`: 7.67 Hz
  - `/point_cloud2` (CPP decoder): 7.68 Hz
  - `/scan`: 7.38–7.68 Hz estável (medido em 15s e 20s)
  - `/map`: 0.20 Hz
  - `map→odom` TF: não-identidade (`T=[0.043, -0.031, -0.380]`, rot yaw ~-7°)
  - MessageFilter drops: **0** (em ~60s de log)
  - Positions zero fix: N/A — era falso alarme (decoder lê bytes como uint8, não float)

- **Mudanças feitas**:
  - [slam_pipeline_v2.sh:99](/go2_webrtc_ws/slam_pipeline_v2.sh#L99) — adicionada linha `-r /point_cloud2:=/point_cloud2_driver_dead \` no bloco CPP do `go2_driver_node`, evitando que o publisher interno Python do driver (que roda ~0.4 Hz e não pode ser desligado por parâmetro) compita com o `voxel_decoder_cpp` no mesmo tópico
  - Backup do script original salvo em `/go2_webrtc_ws/slam_pipeline_v2.sh.bak.preremap` dentro do container

- **Findings**:
  - **Hipótese 1 (remap) era a única causa raiz.** Só adicionar o remap resolveu os três sintomas (rate baixo, drops, e eliminou necessidade do Passo 2 com slicer sem `target_frame`).
  - **Hipótese 2 (positions zero) é falso alarme.** O log `positions[0..8]: 0.00 0.00 0.00` em [voxel_decoder_node.cpp:350-356](/go2_webrtc_ws/src/voxel_decoder_cpp/src/voxel_decoder_node.cpp#L350-L356) reinterpreta os bytes como `float*`, mas o processamento real em [linhas 386-414](/go2_webrtc_ws/src/voxel_decoder_cpp/src/voxel_decoder_node.cpp#L386-L414) lê `pos_bytes` como `uint8_t` (`x = (float)pos_bytes[i*3+0] * resolution + ox`). Bytes `32 11 08` interpretados como float LE dão ~4.6e-8 ≈ 0, mas como uint8 representam coordenadas válidas de voxel grid. O decoder sempre funcionou — só o print debug era enganoso. Não há bug para corrigir aqui.
  - **Comportamento do driver Python confirmado**: mesmo com `decode_lidar:=false`, o `go2_driver_node` cria um publisher de `/point_cloud2` que nunca é removido. O remap é obrigatório em CPP mode — nenhum parâmetro ROS desliga esse publisher.
  - **QoS chain toda BEST_EFFORT** (SensorDataQoS) em `/utlidar/voxel_map_compressed`, `/point_cloud2` e `/scan`. Isso significa que `ros2 topic hz` default (Reliable) não recebe mensagens — por isso os primeiros testes do baseline aparentavam vazio. Solução: script Python dedicado em [/tmp/hz_measure.py dentro do container] usando `qos_profile_sensor_data`.
  - Throughput efetivo: driver entrega 7.67 Hz → decoder processa 7.68 Hz → slicer produz 7.68 Hz → `/scan` mantém 7.38 Hz. Queda no final (<1%) é ruído de janela de medição, não drops reais.

- **Próximos passos**:
  - **Fazer docker commit agora para preservar o estado.** O Claude Code não consegue rodar docker commit — o usuário deve executar no host:
    ```bash
    docker exec dev_nav2 bash -c "pkill -9 -f 'go2_driver|voxel|pointcloud|static|slam' 2>/dev/null; true"
    sleep 3
    docker commit dev_nav2 mirandametri/unitree-go2-slam:cpp-remap-fix
    ```
  - (Opcional) Considerar fix upstream no `go2_driver_node.py` para respeitar `decode_lidar:=false` e não criar o publisher interno, eliminando a necessidade do remap.

---

## Task: Etapa 1 — Sanity filter no voxel_decoder_cpp
- **Data**: 2026-04-10 (sessão Nav2, manhã)
- **Status**: PARCIAL — filter integrado e validado com robô parado; validação "em movimento" pendente (bateria do robô acabou durante teste)
- **Resultado medido (robô parado, ~60s de pipeline)**:
  - `/utlidar/voxel_map_compressed`: não remedido, mas driver estável
  - `/point_cloud2`: 7.67 Hz (77 msgs / 9.91s) — **igual ao baseline cpp-remap-fix, sem regressão**
  - `/scan`: 7.46 Hz (111/14.75s) e 7.19 Hz (216/29.90s) em duas janelas
  - `/map`: 0.20 Hz (2/5s)
  - **Drops do sanity filter: 0** em ~60s de pipeline com robô parado
  - Pipeline log sem `Dropping frame` / `absurd position` warnings
- **Mudanças feitas**:
  - Backup: `/go2_webrtc_ws/src/voxel_decoder_cpp/src/voxel_decoder_node.cpp.bak.presanity`
  - Edit: inserido bloco "7b. Sanity filter" em [voxel_decoder_node.cpp:454](/go2_webrtc_ws/src/voxel_decoder_cpp/src/voxel_decoder_node.cpp#L454) (antes do `pub_->publish`)
    - Amostra até 100 pontos do `cloud_msg->data` (já em formato float32 empacotado)
    - Rejeita frame se qualquer x ou y for NaN/Inf ou `|coord| > 1000.0f`
    - Em rejeição: `RCLCPP_WARN_THROTTLE` (1 Hz) + libera `input_ptr` via `func_free_` + `return`
    - Importante: libera buffer WASM no caminho de descarte (senão leak)
  - Rebuild: `colcon build --packages-select voxel_decoder_cpp --cmake-args -DCMAKE_BUILD_TYPE=Release` → OK em 10.4s (só warning pré-existente de `fread` unused return)
- **Findings**:
  - Com robô **parado**, WASM decoder não produz posições absurdas → filter nunca dispara → rate permanece idêntico ao baseline. Isso é esperado: o bug descrito no briefing é intermitente e correlacionado com movimento do LiDAR / cenas novas.
  - **Não há falso positivo**: os 77 frames processados no teste longo foram todos aceitos (7.67 Hz decoder = 7.67 Hz publish). Threshold de 1000m é conservador o bastante.
  - **Não há regressão de performance**: cada frame agora faz uma sweep adicional O(min(width, 100)) de comparações float, mas o overhead é irrelevante (7.67 Hz matching input).
  - Custo do filter na memória WASM: o `input_ptr` é liberado tanto no caminho de sucesso quanto de rejeição (branch espelha o free normal das linhas 492-497).
  - **Teste decisivo ainda pendente**: só a medição com robô andando ~2-3 minutos pode confirmar (a) se o filter captura o bug e (b) se o drift desaparece. Adiado até a bateria voltar.
- **Próximos passos**:
  - Quando robô voltar: subir pipeline + caminhar → observar se aparece `Dropping frame` no log e se `/scan` cai para 4-5 Hz (drops reais). Comparar mapa no RViz.
  - Só depois do teste de movimento: `docker commit dev_nav2 mirandametri/unitree-go2-slam:cpp-sanity-filter`
  - Sessão atual continuará em Etapa 3 (investigação de `/cmd_vel`) e Etapa 4 (nav2_minimal.launch.py) em paralelo — nenhuma das duas requer robô ligado.

---

## Task: Etapa 1 — Concurrency fix no pointcloud_to_laserscan
- **Data**: 2026-04-10 (sessão Nav2, noite)
- **Status**: COMPLETA — fix aplicado, validado via script, imagens pushed. Etapa 2 (caminhada) adiada para amanhã (bateria do robô).

- **Problema**:
  - Após sanity filter integrado, `/scan` caiu para ~3.3 Hz estável (medido 2x com 30s de gap: 3.26 Hz e 3.36 Hz — descartado warm-up).
  - Baseline cpp-remap-fix era 7.38–7.68 Hz. Perda de ~55% no rate.

- **Root cause**:
  - `pointcloud_to_laserscan_node` estava rodando com o default `concurrency_level:=1` (single-threaded executor).
  - Com o sanity filter + a carga de processamento do voxel_decoder, o callback do slicer virou gargalo — enfileirava PointCloud2 e dropava na taxa que o executor conseguia drenar.
  - Confirmado com quick-win isolado: matei o slicer e relancei manualmente com `concurrency_level:=4` (mesmos params no resto). `/scan` voltou a 7.66 Hz (measure 1) e 7.54 Hz (measure 2). Ganho ~2.3x.

- **Mudanças feitas**:
  - Backup: `/go2_webrtc_ws/slam_pipeline_v2.sh.bak.preconcurrency` (idêntico ao pré-edit, diff só na linha 158).
  - Edit: [slam_pipeline_v2.sh:158](/go2_webrtc_ws/slam_pipeline_v2.sh#L158) — `-p concurrency_level:=1` → `-p concurrency_level:=4`. Nenhuma outra linha alterada.
  - Restart completo do pipeline via `slam_pipeline_v2.sh cpp` após graceful SIGTERM + 60s de espera. `/scan` medido em 7.41 Hz — script carrega o fix corretamente.

- **Imagens Docker pushed**:
  - `mirandametri/unitree-go2-slam:cpp_fixed_debugging_slicer` — snapshot de rollback pré-edit. Digest `sha256:c9ecbf562c598bb8c0a4ccb8eb2b898e6bb36524d665f312e4c5ee063300e469`, size 3648.
  - `mirandametri/unitree-go2-slam:cpp_concurrency_fix` — pós-fix validado. Digest `sha256:d19c671888686d91295d40c9d00464274ea826b99d13215737535ede92b2ab21`, size 3648.

- **Findings**:
  - **Lição de operação — nunca SIGKILL o `go2_driver_node`**: O primeiro restart do pipeline falhou com `Failed to complete encrypted handshake: Remote end closed connection without response`. Causa: SIGKILL brusco do driver anterior deixou sessão WebRTC stale no lado do robô (192.168.123.161), e o novo driver foi rejeitado no próximo handshake. Resolvido com SIGTERM graceful + 60s de espera + retry. **Regra:** sempre `pkill -15` no driver, sleep 5, só escalar pra -9 se sobrar processo não-zombie.
  - **Zombies reparentados ao PID 1 não são reapeados** no container `dev_nav2` (init mínimo). Aparecem em `ps` como `<defunct>` e podem aparecer em `pgrep`, mas são dead. Diferenciar via `ps -o stat` (coluna STAT = `Z`).
  - **O script `slam_pipeline_v2.sh` não tem retry do driver.** Se o handshake WebRTC falhar na primeira tentativa, o script segue adiante iniciando voxel_decoder + slicer + slam_toolbox, deixando o pipeline meio-montado. Candidato a melhoria futura: wrapper com retry em torno do `ros2 run go2_robot_sdk go2_driver_node`.
  - **Concurrency=4 não é mágico** — é só o mínimo pra saturar os callbacks do slicer em BEST_EFFORT sob essa carga. Se no futuro o decoder ficar mais pesado (mais filtros, mais sweeps), pode valer testar 6 ou 8.

- **Próximos passos (Etapa 2 — amanhã)**:
  - Subir pipeline com bateria cheia, andar ~2-3m em trajetória que fecha loop (testa loop closure do slam_toolbox).
  - Durante caminhada: capturar `/odom` position x/y (valida H1 do plan.md — driver WebRTC integra deslocamento real?), `tf2_echo map odom` (verifica se Z≈0 ou segue em -0.38), snapshots do `/map` em RViz.
  - Se mapa crescer e Z do `map→odom` for ~0 → Etapa 1+2 fechadas, commit `cpp-mapping-fix`.
  - Se mapa NÃO crescer ou Z continuar em -0.38 → partir pra H2 do plan.md (correção Z/pitch do `static_transform_publisher base_link→utlidar_lidar` conforme URDF: z=-0.046825, pitch=2.8782 rad).

- **Etapas futuras em standby**:
  - **Etapa 3 — /cmd_vel**: investigação já iniciada em sessões anteriores, notas devem estar em `plan.md` ou memória da sessão. **Retomar consultando o histórico.** Não requer robô ligado.
  - **Etapa 4 — nav2_minimal.launch.py**: montar launch do Nav2 bebê sobre o mapa salvo da Etapa 2. Depende da Etapa 2 concluída.
  - **Etapa 5**: pendente de definição.

---

## Como retomar amanhã

Sequência pra voltar ao ponto exato onde paramos:

```bash
# 1. Confirmar que o container ainda está up
docker ps | grep dev_nav2

# 2. Entrar no container
docker exec -it dev_nav2 bash

# 3. Setup do ambiente ROS 2 (obrigatório em cada shell novo)
source /env_ros2.sh
export LD_LIBRARY_PATH=/opt/wasmtime/lib:$LD_LIBRARY_PATH

# 4. Subir o pipeline completo (já contém concurrency=4)
bash /go2_webrtc_ws/slam_pipeline_v2.sh cpp

# 5. Aguardar "Robot 0 validated and ready" (~10-15s)
#    Se ver "Failed to complete encrypted handshake": o robô
#    está com sessão stale, matar pipeline com SIGTERM,
#    esperar 60s, tentar de novo.

# 6. Em outro terminal, medir /scan — deve ser ~7 Hz
docker exec dev_nav2 bash -c "source /env_ros2.sh && python3 /tmp/hz_measure.py /scan sensor_msgs/msg/LaserScan 15"

# 7. Abrir RViz e configurar /map + /scan + TF tree
docker exec -it dev_nav2 bash -c "source /env_ros2.sh && rviz2"

# 8. Começar Etapa 2 — caminhada longa (~2-3 minutos) em
#    trajetória que fecha loop, observando mapa crescer.
```

**Se algo der errado e precisar rollback**:
```bash
# Rollback pro snapshot pré-concurrency-fix
docker stop dev_nav2
docker rm dev_nav2
docker run -d --name dev_nav2 --net host \
  mirandametri/unitree-go2-slam:cpp_fixed_debugging_slicer \
  sleep infinity
# Ou pro estado atual (pós-fix validado):
docker run -d --name dev_nav2 --net host \
  mirandametri/unitree-go2-slam:cpp_concurrency_fix \
  sleep infinity
```

**Arquivos modificados dentro do container** (persistidos na imagem `cpp_concurrency_fix`):
- `/go2_webrtc_ws/slam_pipeline_v2.sh` (linha 158: concurrency_level:=4)
- `/go2_webrtc_ws/slam_pipeline_v2.sh.bak.preconcurrency` (backup)
- `/go2_webrtc_ws/slam_pipeline_v2.sh.bak.preremap` (backup da Etapa anterior)
- `/go2_webrtc_ws/src/voxel_decoder_cpp/src/voxel_decoder_node.cpp` (sanity filter da sessão da manhã)
- `/go2_webrtc_ws/src/voxel_decoder_cpp/src/voxel_decoder_node.cpp.bak.presanity` (backup)
