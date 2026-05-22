# Handoff — Nav2 Etapa 5 (Teste Fisico)

Data: 2026-04-12. Proximo passo: teste fisico com robo.

---

## 1. Estado atual do projeto

Pipeline SLAM CPP funcional e validado (imagem `map-complete`): `/scan` 7.12 Hz, `/point_cloud2` 7.68 Hz, `/odom` 18.69 Hz, TF `map->odom` `[-0.008, -0.000, -0.019]`, 0 drops do sanity filter, concurrency=4 no slicer. Nesta sessao criamos os arquivos Nav2 (params + launch) adaptados de Humble para Foxy, validamos com dry run completo — todos os plugins carregaram sem erro. Falta: criar mapa novo (usuario caminhar), subir Nav2, enviar primeiro goal. Sanity filter do voxel_decoder eh codigo morto (nunca dispara porque dados processados sao `uint8 * resolution + origin`, faixa 0-25m, threshold 1000m inalcancavel) — inofensivo, nao precisa fix urgente.

---

## 2. Ultima coisa feita com sucesso

Dry run do Nav2 launch (`nav2_minimal.launch.py`) no container `dev_nav2` (imagem `cpp_concurrency_fix`). Todos os nos inicializaram: map_server carregou `mapa_nav2_v1` (210x170 @ 0.05m), AMCL configurou, DWB com 7 critics carregou, NavfnPlanner inicializou, recoveries_server criou Spin/BackUp/Wait, bt_navigator parseou BT XML com sucesso. Unico "erro": `Timed out waiting for transform base_link to map` — esperado pois pipeline SLAM nao estava rodando (sem TFs). Desaparece quando SLAM + Nav2 rodam juntos.

---

## 3. Arquivos criados nesta sessao

Todos dentro do container `dev_nav2`:

| Arquivo | Path | Descricao |
|---------|------|-----------|
| Nav2 params | `/go2_webrtc_ws/config/nav2_params.yaml` | Config completa Nav2 Foxy-compatible, baseada no repo oficial adaptada |
| Nav2 launch | `/go2_webrtc_ws/launch/nav2_minimal.launch.py` | Launch standalone: map_server + AMCL + controller + planner + recoveries + bt_navigator + waypoint_follower + 2 lifecycle_managers |

Tambem atualizado no host: `/home/jorgemetri/unitree_go2_edu/commands.md` — adicionados comandos de salvar mapa e subir/parar Nav2.

**ATENCAO:** Estes arquivos vivem DENTRO do container. Se o container for recriado a partir da imagem `cpp_concurrency_fix`, eles se perdem. Fazer `docker commit` apos validacao completa.

---

## 4. Decisoes confirmadas na Etapa 3

Verbatim das instrucoes do usuario:

1. **robot_model_type**: usar string `"differential"` (sintaxe Foxy). NAO usar namespace `nav2_amcl::DifferentialMotionModel` — isso eh Galactic+.

2. **BT XML**: nao hardcodar caminho. Usa `get_package_share_directory('nav2_bt_navigator')` e determina em runtime. Arquivo Foxy disponivel: `navigate_w_replanning_and_recovery.xml` (equivalente mais proximo de "navigate_to_pose com replanning e recovery").

3. **cmd_vel bridge**: Opcao A (remap simples). No controller_server: `remappings=[('cmd_vel', 'cmd_vel_out')]`. NAO instalar twist_mux nesta rodada.

4. **Planner**: `NavfnPlanner`. Sem SmacPlannerHybrid, sem SmacPlanner2D (SmacPlanner2D existe em Foxy mas tem bugs conhecidos — NavFn eh battle-tested).

5. **Recovery**: `recoveries_server` com plugins `nav2_recoveries/Spin`, `nav2_recoveries/BackUp`, `nav2_recoveries/Wait`. Removido AssistedTeleop (nao existe em Foxy).

6. **Parametros conservadores iniciais** (override dos valores oficiais):
   - max_vel_x: 0.3 (era 3.0 — 10x menor pra primeiro teste seguro)
   - max_vel_theta: 0.5 (era 3.0)
   - controller_frequency: 3.0 (mantem)
   - inflation_radius local: 0.55 (mantem)
   - inflation_radius global: 0.25 (mantem)
   - laser_max_range: 12.0 (era 20.0 — alinha com nosso slicer)
   - footprint retangular mantido: `[[0.36,0.2],[0.36,-0.2],[-0.45,-0.2],[-0.45,0.2]]`

7. **Criar 2 arquivos**: nav2_params.yaml + nav2_minimal.launch.py. NAO commit Docker. NAO testar com robo. So validacoes offline.

8. **Etapa 4**: reportar output completo do dry run. Se algum plugin falhar ao carregar, ajustar e re-validar ANTES de dizer "completo".

---

## 5. Substituicoes Humble -> Foxy

| # | Item Humble | Foxy | Razao |
|---|-------------|------|-------|
| 1 | `nav2_smac_planner/SmacPlannerHybrid` | `nav2_navfn_planner/NavfnPlanner` | SmacPlannerHybrid nao existe em Foxy (adicionado em Galactic). SmacPlanner2D existe mas tem bugs. NavFn eh battle-tested. |
| 2 | `nav2_amcl::OmniMotionModel` | `"differential"` (string) | Classe OmniMotionModel adicionada em Galactic. Foxy aceita strings: `"differential"`, `"omnidirectional"`. Go2 tem max_vel_y=0 → differential correto. |
| 3 | `behavior_server` + `nav2_behaviors/Spin` etc | `recoveries_server` + `nav2_recoveries/Spin` etc | Renomeado entre Foxy e Humble. Pacote em Foxy: `nav2_recoveries`. Config key: `recovery_plugins` (nao `behavior_plugins`). |
| 4 | `nav2_behaviors/AssistedTeleop` | removido | Plugin nao existe em Foxy. |
| 5 | `navigate_to_pose_w_replanning_and_recovery.xml` | `navigate_w_replanning_and_recovery.xml` | BT XML tem nome diferente em Foxy. Conteudo equivalente: ComputePathToPose + FollowPath + Spin + Wait + ClearCostmap. |
| 6 | `goal_checker_plugins` (plural, lista) | `goal_checker_plugin` (singular, string) | API do controller_server mudou entre distros. |
| 7 | 40+ BT plugin_lib_names | 21 plugins (Foxy default set) | Muitos BT nodes listados no Humble nao existem em Foxy (e.g. `nav2_controller_cancel_bt_node`, `nav2_path_longer_on_approach_bt_node`). Usamos o set do Foxy default `/opt/ros/foxy/share/nav2_bringup/params/nav2_params.yaml`. |

Adicional Foxy-specifico:
- Sub-namespaces `_rclcpp_node` (e.g. `amcl_rclcpp_node`, `bt_navigator_rclcpp_node`) adicionados — Foxy requer.
- `use_sim_time: False` em todos os nos (era `True` no Foxy default, `False` no oficial Humble — nos usamos `False` porque eh robo real).

---

## 6. Output do dry run (resumo)

Log completo em `/tmp/nav2_dryrun.log` dentro do container (se container ainda vivo).

### Startup (sem erros)
```
9 processos started: map_server, amcl, lifecycle_manager_localization,
controller_server, planner_server, recoveries_server, bt_navigator,
waypoint_follower, lifecycle_manager_navigation
```

### Localization lifecycle (OK)
```
map_server: Loading mapa_nav2_v1.yaml → 210x170 @ 0.05m/pix → Activating
amcl: Configuring → initTransforms → initPubSub → Subscribed to map → Received 210x170 map → Activating
lifecycle_manager_localization: "Managed nodes are active"
```

### Navigation lifecycle (OK)
```
controller_server: Controller frequency 3.0Hz → voxel_layer subscribed /scan → inflation_layer initialized
  → progress_checker (SimpleProgressChecker) → general_goal_checker (SimpleGoalChecker)
  → FollowPath (dwb_core::DWBLocalPlanner) → 7 critics loaded:
    RotateToGoal, Oscillation, BaseObstacle, GoalAlign, PathAlign, PathDist, GoalDist
planner_server: global_costmap → static_layer (transient_local /map) → obstacle_layer (/scan) → inflation_layer
  → GridBased (NavfnPlanner) configured → costmap resized 210x170
recoveries_server: Spin (nav2_recoveries/Spin) → BackUp → Wait — all configured
bt_navigator: BT loaded → ComputePathToPose, FollowPath, ClearGlobalCostmap, ClearLocalCostmap,
  Spin, Wait — all BtActionNode/BtServiceNode initialized
waypoint_follower: configured
```

### Esperado (nao-erro)
```
global_costmap: "Timed out waiting for transform from base_link to map" (loop 0.5Hz)
→ normal: pipeline SLAM nao estava rodando, frame "map" nao existe sem AMCL/SLAM publicando TFs.
```

### Erros reais: ZERO

---

## 7. Validacoes PENDENTES antes do teste fisico

### a) frame_id do /scan e TF base_link -> utlidar_lidar

O `voxel_decoder_node.cpp` publica `/point_cloud2` com `frame_id = msg->frame_id` (fix ja aplicado). O `static_transform_publisher` em `slam_pipeline_v2.sh:127` publica `base_link → utlidar_lidar` com `x=0.289 y=0 z=0.08 rpy=0,0,0`.

URDF `go2.urdf` tem `radar_joint`: `xyz="0.28945 0 -0.046825" rpy="0 2.8782 0"`. Discrepancia de Z (0.08 vs -0.047) e pitch (0 vs 2.878 rad). Isto causa `map→odom` Z=-0.38 em baseline.

**Decisao pendente:** corrigir o static TF antes do teste Nav2? O TF errado nao impede Nav2 de funcionar (AMCL usa scan 2D), mas degrada qualidade da localizacao. Recomendacao: testar primeiro com TF atual, corrigir depois se localizacao estiver ruim.

### b) Mapa a usar

Container atual (`cpp_concurrency_fix`) tem `mapa_nav2_v1` (210x170, corredor). Imagem `map-complete` tem `mapa_corredor_apt` (mapa mais completo).

**Decisao do usuario:** criar mapa novo do zero caminhando, salvar como `mapa_corredor_apt`. Comandos de salvar mapa ja documentados em `commands.md`. Sequencia: subir SLAM → caminhar ~3-4 min → dizer "parei" → rodar comandos de save.

### c) Modo walk/trot do Go2

O `go2_driver_node` aceita comandos via `/cmd_vel_out` (Twist). Nav2 publica Twist com max_vel_x=0.3. Mas o Go2 tem modos de locomocao (walk, trot, stand) controlados pelo firmware.

**Perguntas abertas:**
- O driver WebRTC traduz Twist diretamente para movimento do robo?
- Precisa o robo estar em modo "walk" ou "trot" antes de receber Twist?
- O app Unitree precisa estar desconectado pra WebRTC funcionar?

Grep do driver:
```
go2_driver_node.py:199 → subscribes 'cmd_vel_out' (Twist)
go2_driver_node.py:256 → _on_cmd_vel(msg, robot_id) → robot_control_service.handle_cmd_vel(x, y, z)
```

O `handle_cmd_vel` repassa via WebRTC API. Provavelmente funciona direto, mas precisa teste.

---

## 8. Plano de teste fisico (7 passos)

### Pre-requisitos
- Bateria >= 50%
- Espaco livre >= 3x3m
- Usuario fisicamente perto do robo
- App Unitree desconectado

### Passos

1. **Subir pipeline SLAM**
   ```bash
   docker exec -d dev_nav2 bash -c "source /env_ros2.sh && export LD_LIBRARY_PATH=/opt/wasmtime/lib:\$LD_LIBRARY_PATH && bash /go2_webrtc_ws/slam_pipeline_v2.sh cpp > /tmp/pipeline.log 2>&1"
   sleep 30
   docker exec dev_nav2 grep "validated and ready" /tmp/pipeline.log
   ```

2. **Validar pipeline** (check rapido de `check_commands.md`)

3. **Usuario abre RViz** (Fixed Frame: map, /map Volatile, /scan Best Effort)

4. **Usuario caminha ~3-4 min** — Claude monitora Hz + drops em paralelo. Padrao: quadrado, fechar loop, devagar (~0.3 m/s), pausa 2s antes de cada curva.

5. **Usuario diz "parei"** — rodar comandos de salvar mapa (em `commands.md` secao "Salvar Mapa Novo")

6. **Subir Nav2**
   ```bash
   docker exec -d dev_nav2 bash -c "source /env_ros2.sh && ros2 launch /go2_webrtc_ws/launch/nav2_minimal.launch.py map:=/go2_webrtc_ws/maps/mapa_corredor_apt/mapa_corredor_apt.yaml > /tmp/nav2.log 2>&1"
   sleep 15
   ```
   Verificar lifecycle: todos `active`.

7. **Primeiro goal: 50cm em linha reta**
   - Usuario: 2D Pose Estimate no RViz (posicao atual do robo)
   - Usuario: Nav2 Goal a **50cm** em linha reta (sem obstaculos)
   - Claude monitora `/cmd_vel_out` (Twist > 0 = Nav2 mandando comandos)
   - Se robo move → SUCESSO
   - Se robo nao move mas Twist > 0 → problema no bridge cmd_vel
   - Se Twist = 0 → problema no planner/controller (checar /tmp/nav2.log)

### Apos sucesso
```bash
docker commit dev_nav2 mirandametri/unitree-go2-slam:nav2-working
```

---

## 9. Regras de operacao herdadas

### SIGTERM, nunca SIGKILL no driver
- `pkill -15 -f go2_driver` sempre. NUNCA `-9`.
- Apos matar driver, esperar **60 segundos** antes de re-subir (sessao WebRTC expira no lado do robo em `192.168.123.161`).
- Se handshake falhar ("Failed to complete encrypted handshake"): esperar mais 60s, tentar de novo. Se 2x falhar: pedir usuario reconectar no app Unitree.

### Imagens Docker

| Tag | Conteudo |
|-----|----------|
| `cpp_concurrency_fix` | Todos os fixes (remap, sanity filter, concurrency=4). Sem mapa novo. Container `dev_nav2` atual usa esta. |
| `map-complete` | = cpp_concurrency_fix + mapa `mapa_corredor_apt`. Baseline de referencia. |
| `cpp_fixed_debugging_slicer` | Snapshot pre-concurrency-fix. Rollback de seguranca. |

### Setup bash (obrigatorio em cada shell)
```bash
source /env_ros2.sh
export LD_LIBRARY_PATH=/opt/wasmtime/lib:$LD_LIBRARY_PATH
```

### Fixes ja aplicados (nao reverter)
1. `slam_pipeline_v2.sh:99` — remap `/point_cloud2:=/point_cloud2_driver_dead` no driver CPP mode
2. `voxel_decoder_node.cpp` — `cloud_msg->header.frame_id = msg->frame_id` (era hardcoded `"utlidar_lidar"`)
3. `voxel_decoder_node.cpp` — sanity filter (codigo morto mas inofensivo, threshold 1000m inalcancavel)
4. `slam_pipeline_v2.sh:158` — `concurrency_level:=4` no pointcloud_to_laserscan

### QoS gotcha
Todos os topicos do pipeline sao **BEST_EFFORT** (SensorDataQoS). `ros2 topic hz` default (Reliable) nao recebe mensagens. Usar `/tmp/hz_measure.py` dentro do container.

### Arquivos de referencia no host
- `~/Desktop/git_repositories/go2_ros2_sdk/` — repo oficial abizovnuralem (READ-ONLY, Humble)
- `/home/jorgemetri/unitree_go2_edu/` — nossos docs (tasks.md, plan.md, check.md, check_commands.md, commands.md)

### Rede
- Robo: `192.168.123.161` (WebRTC)
- SSH robo (raro): `ssh unitree@192.168.123.18` senha `123`
- Host: `jorgemetri-H110`, interface `enp1s0`
- ROS_DOMAIN_ID=42, RMW=rmw_cyclonedds_cpp

### Processos esperados do pipeline SLAM (10 = 5 pares)
`go2_driver_node`, `voxel_decoder_node`, `static_transform_publisher`, `pointcloud_to_laserscan_node`, `async_slam_toolbox_node` — cada um aparece 2x (wrapper ros2 run + processo real). Se 20 → pipeline duplicado.
