# Unitree Go2 EDU — Navegação Autônoma

> Projeto de SLAM + navegação autônoma para o robô quadrupede Unitree Go2 EDU,
> usando ROS 2 Foxy + Nav2 + slam_toolbox em arquitetura onboard (Jetson Orin NX).

---

## 1. Visão geral

Este repositório contém todo o código, configurações, mapas, scripts de
operação e documentação para fazer o Unitree Go2 EDU navegar autonomamente
em ambientes indoor mapeados.

### 1.1. Stack tecnológica

| Camada | Tecnologia | Versão |
|---|---|---|
| Robô | Unitree Go2 EDU | — |
| Compute onboard | NVIDIA Jetson Orin NX | JetPack R35.3.1 |
| OS base | Ubuntu | 20.04 (aarch64) |
| ROS | ROS 2 Foxy | (EOL — planejado migrar para Humble) |
| Middleware DDS | CycloneDDS | rmw_cyclonedds_cpp |
| Conteinerização | Docker | 24.0.5 |
| SLAM 2D | slam_toolbox | — |
| Navegação | Nav2 | (NavfnPlanner + DWB + AMCL) |
| Decoder LiDAR | voxel_decoder_cpp (custom) | wasmtime v14.0.4 |
| LiDAR | Unitree integrado | ~12m alcance, 16 anéis |
| Transporte | WebRTC | sessão local 192.168.123.161 |

### 1.2. Estado arquitetural

O projeto passou por uma migração de arquitetura:

```
Antes (offboard cabo):           Agora (onboard Jetson):
                                
[Notebook] ⇄ cabo ⇄ [Robô]      [Notebook] ⇄ WiFi ⇄ [Robô + Jetson]
   |                                |                    |
 SLAM                             RViz                  SLAM
 Nav2                          (visualização)           Nav2
 RViz                                                   (tudo local)

Loop /odom → /cmd_vel:           Loop /odom → /cmd_vel:
50-100ms (variável)              5-15ms (estável)
```

A migração resolveu três problemas:

1. `/scan` caía de 7.6 Hz para 4-7 Hz por congestão de rede
2. TF `map → odom` driftava em movimento
3. Loop de controle dependia da estabilidade do WiFi

Loop de controle agora vive dentro da Jetson. WiFi só carrega telemetria de
visualização (não-crítico, tolera latência).

---

## 2. Estrutura do repositório

```
unitree_go2_edu/
├── README.md                          ← este arquivo
├── .gitignore
│
├── docs/                              ← Documentação
│   ├── architecture.md                ← Arquitetura detalhada (este conteúdo expandido)
│   ├── handoffs/                      ← Snapshots de progresso por sessão
│   │   ├── handoff_nav2_etapa5.md
│   │   ├── handoff_nav2_etapa6.md
│   │   └── handoff_migracao_onboard.md
│   ├── tutorials/                     ← Tutoriais passo-a-passo
│   │   ├── autonomous_navigation.md
│   │   ├── visualizar_mapa.md
│   │   └── commit_e_push_docker.md
│   ├── guides/                        ← Guias de referência
│   │   ├── nav2_params_guide.pdf      ← Guia detalhado do nav2_params.yaml
│   │   └── plano_migracao_onboard.md  ← Plano completo de migração
│   └── decisions/                     ← Decisões arquiteturais
│       ├── 01_offboard_vs_onboard.md
│       ├── 02_foxy_mantido.md
│       └── 03_dockerfile_vs_commit.md
│
├── docker/                            ← Tudo relacionado a containers
│   ├── Dockerfile.amd64               ← Build para notebook x86 (rollback/dev)
│   ├── Dockerfile.arm64               ← Build para Jetson aarch64 (produção)
│   ├── .dockerignore
│   └── entrypoint.sh                  ← Script de inicialização do container
│
├── src/                               ← Código-fonte ROS 2
│   ├── voxel_decoder_cpp/             ← Decoder do LiDAR Unitree (custom)
│   │   ├── src/voxel_decoder_node.cpp
│   │   ├── CMakeLists.txt
│   │   └── package.xml
│   ├── go2_robot_sdk/                 ← Driver WebRTC
│   └── README.md                      ← Explicação de cada pacote
│
├── config/                            ← Configurações Nav2 e SLAM
│   ├── nav2_params.yaml               ← Configuração Nav2 (Foxy-compatible)
│   └── mapper_params_online_async.yaml ← Configuração slam_toolbox
│
├── launch/                            ← Launch files ROS 2
│   ├── nav2_minimal.launch.py         ← Nav2 standalone
│   └── slam_pipeline_v2.sh            ← Pipeline SLAM com fixes aplicados
│
├── maps/                              ← Mapas salvos
│   ├── minha_casa_1/                  ← Mapa do apartamento (atual)
│   │   ├── minha_casa_1.yaml
│   │   ├── minha_casa_1.pgm
│   │   ├── minha_casa_1.data
│   │   └── minha_casa_1.posegraph
│   └── backup/                        ← Mapas antigos preservados
│
├── scripts/                           ← Scripts de operação
│   ├── pipeline/                      ← Subir/parar pipeline SLAM
│   │   ├── b_subir_pipeline.sh
│   │   ├── c_check_rapido.sh
│   │   └── check_hz.sh
│   ├── nav2/                          ← Subir Nav2
│   │   ├── step6_0.sh                 ← Mata slam_toolbox
│   │   ├── step6_1.sh                 ← Confirma 8 procs
│   │   └── up_nav2/
│   │       ├── step0.sh
│   │       ├── step1.sh               ← Sobe Nav2
│   │       ├── step2.sh               ← Conta procs
│   │       └── step3.sh               ← Lifecycle check
│   ├── save_map/                      ← Salvar mapa novo
│   │   ├── save0.sh
│   │   ├── save1.sh
│   │   ├── save2.sh
│   │   ├── save3.sh
│   │   └── save4.sh
│   ├── teardown/                      ← Matar tudo
│   │   └── teardown_total.sh
│   └── tools/                         ← Utilitários
│       ├── hz_measure.py              ← Medir Hz de tópicos BEST_EFFORT
│       └── loop_waypoints.py          ← Patrulha em loop
│
├── checks/                            ← Validações (formato .md)
│   ├── check_commands.md              ← 9 validações de pipeline saudável
│   └── pre_flight_jetson.md           ← Pré-flight pra subir Jetson
│
└── archive/                           ← Coisas antigas mas valiosas
    ├── plan.md                        ← Plano original de debug
    ├── tasks.md                       ← Log histórico de tarefas
    └── check.md                       ← Checklist detalhada original
```

### 2.1. Princípios da estrutura

- **`src/` espelha workspace ROS 2**: assim você pode rodar `colcon build`
  apontando diretamente para esta pasta dentro do container.
- **`config/` e `launch/` são raiz**: importados pelo Dockerfile via `COPY`
  pra não duplicar dentro de `src/`.
- **`scripts/` agrupados por intenção** (pipeline, nav2, save_map, teardown),
  não por ordem de execução. Quem chega novo entende olhando os nomes.
- **`docs/` separa por tipo** (handoffs, tutorials, guides, decisions). Não
  mistura "como fazer X" com "por que decidimos Y".
- **`maps/` versionado** porque mapas são caros de gerar e queremos
  reproduzibilidade. Se ficarem >100MB, considerar Git LFS.
- **`archive/` sem culpa**: documentos históricos não se perdem, mas saem
  do caminho de quem está procurando o que está atual.

---

## 3. Arquitetura do sistema

### 3.1. Topologia onboard (estado atual)

```
┌──────────────────────────────┐      ┌────────────────────────────────┐
│  Notebook (visualização)     │      │  Robô Go2 EDU                  │
│  ───────────────────────────  │      │  ────────────────────────────  │
│  - RViz                       │ WiFi │  ┌──────────────────────────┐  │
│  - Documentação               │◄────►│  │ Jetson Orin NX           │  │
│  - Edição de código           │ DDS  │  │ ──────────────────────── │  │
│  - Git push                   │ ROS2 │  │ Container dev_nav2       │  │
│                               │      │  │ ──────────────────────── │  │
│                               │      │  │ - voxel_decoder_cpp      │  │
│                               │      │  │ - pointcloud_to_laser    │  │
│                               │      │  │ - slam_toolbox / AMCL    │  │
│                               │      │  │ - Nav2 (planner + DWB)   │  │
│                               │      │  │ - go2_driver (WebRTC)    │  │
│                               │      │  └────────┬─────────────────┘  │
│                               │      │           │ localhost          │
│                               │      │           │ WebRTC             │
│                               │      │  ┌────────▼─────────────────┐  │
│                               │      │  │ LiDAR + IMU + motores    │  │
│                               │      │  │ (192.168.123.161)        │  │
│                               │      │  └──────────────────────────┘  │
└──────────────────────────────┘      └────────────────────────────────┘
```

### 3.2. Pipeline de dados

```
LiDAR Unitree
     │
     │ WebRTC (binário voxel-comprimido)
     ▼
/utlidar/voxel_map_compressed  (~7.7 Hz)
     │
     ▼
[voxel_decoder_cpp]            ← wasmtime descomprime
     │
     ▼
/point_cloud2                  (~7.7 Hz, BEST_EFFORT)
     │
     ▼
[pointcloud_to_laserscan]      ← concurrency_level=4 (fix crítico)
     │
     ▼
/scan                          (~7.5 Hz)
     │
     ├──► [slam_toolbox]       (mapeamento)
     │         │
     │         ▼
     │      /map
     │
     └──► [AMCL]                (localização — depois do mapa salvo)
               │
               ▼
            TF map→odom
               │
               ▼
            [Nav2 planner + controller]
               │
               ▼
            /cmd_vel_out
               │
               ▼
            [go2_driver] → WebRTC → motores
```

### 3.3. Tópicos críticos

| Tópico | QoS | Freq esperada | Quem publica | Quem consome |
|---|---|---|---|---|
| `/utlidar/voxel_map_compressed` | BestEffort | 7.7 Hz | go2_driver | voxel_decoder_cpp |
| `/point_cloud2` | BestEffort | 7.7 Hz | voxel_decoder_cpp | pointcloud_to_laserscan |
| `/scan` | BestEffort | 7.5 Hz | pointcloud_to_laserscan | slam_toolbox, AMCL, costmap |
| `/odom` | Reliable | 18 Hz | go2_driver | AMCL, controller |
| `/map` | Reliable + Transient Local | latched | map_server (Nav2) | costmap, RViz |
| `/cmd_vel_out` | Reliable | event-driven | controller_server | go2_driver |
| `/initialpose` | Reliable + Transient Local | event-driven | RViz (ou script) | AMCL |

**Gotcha:** todos os tópicos do pipeline sensorial são BEST_EFFORT (SensorDataQoS).
`ros2 topic hz` no default (Reliable) não recebe mensagens deles. Usar
`scripts/tools/hz_measure.py`.

---

## 4. Fluxo de uso

### 4.1. Mapeamento (gerar mapa novo)

```
1. Pré-requisitos        scripts/pipeline/b_subir_pipeline.sh
                         scripts/pipeline/c_check_rapido.sh

2. RViz (Fixed Frame: map, /map=Volatile, /scan=BestEffort)

3. Caminhar              ~3-4 min, fechar loop, ~0.3 m/s

4. Salvar                export MAP_NAME=nome_do_mapa
                         scripts/save_map/save0.sh  → cria diretório
                         scripts/save_map/save1.sh  → save_map
                         scripts/save_map/save2.sh  → serialize posegraph
                         scripts/save_map/save3.sh  → confirma 4 arquivos
                         scripts/save_map/save4.sh  → mostra dimensões

5. Visualizar            docs/tutorials/visualizar_mapa.md
```

### 4.2. Navegação autônoma (sobre mapa salvo)

```
1. Pré-requisitos        Pipeline + RViz rodando (igual mapeamento)

2. Matar slam_toolbox    scripts/nav2/step6_0.sh
                         scripts/nav2/step6_1.sh  → confirma 8 procs

3. Subir Nav2            export MAP_NAME=minha_casa_1
                         scripts/nav2/up_nav2/step0.sh
                         scripts/nav2/up_nav2/step1.sh  → ~25s
                         scripts/nav2/up_nav2/step2.sh  → ~11 procs
                         scripts/nav2/up_nav2/step3.sh  → lifecycle check

4. Bootstrap AMCL        docs/tutorials/autonomous_navigation.md (Etapa 8)
                         (publica /initialpose, AMCL passa a publicar TF)

5. RViz                  Fixed Frame: map (TopDownOrtho recomendado)
                         /map = TransientLocal
                         /scan = BestEffort
                         /particlecloud = PoseArray

6. 2D Pose Estimate      Clica + arrasta na posição/orientação real do robô

7. 2D Goal Pose          Primeiro 50cm linha reta, depois incrementa

8. Patrulha em loop      scripts/tools/loop_waypoints.py
                         (depois de definir waypoints específicos)
```

### 4.3. Teardown

```bash
bash scripts/teardown/teardown_total.sh
```

Mata Nav2 + pipeline, respeita SIGTERM no driver (60s WebRTC).

---

## 5. Regras operacionais críticas

Estas regras são herdadas de **muitas sessões de debug**. Violar = travar.

### 5.1. NUNCA SIGKILL no go2_driver_node

```bash
# CERTO
pkill -15 -f go2_driver
sleep 60  # OBRIGATÓRIO: sessão WebRTC expira no robô

# ERRADO  
pkill -9 -f go2_driver  # ← deixa sessão stale, próximo handshake falha
```

Se `Failed to complete encrypted handshake` aparecer: SIGTERM + esperar
60s + tentar de novo. Máximo 2 tentativas antes de pedir reiniciar
robô/app Unitree.

### 5.2. App Unitree FECHADO durante operação

App no celular compete pela sessão WebRTC. Fechar antes de subir pipeline.

### 5.3. Setup bash obrigatório em cada shell novo

Dentro do container:

```bash
source /env_ros2.sh
export LD_LIBRARY_PATH=/opt/wasmtime/lib:$LD_LIBRARY_PATH
```

### 5.4. Verificar processos antes de subir qualquer coisa

`docker exec -d` não verifica duplicação. SEMPRE rodar:

```bash
docker exec dev_nav2 ps -eo pid,stat,cmd | grep -v ' Z' | wc -l
```

Esperado: 0 (estado limpo) ou 8 (pipeline sem slam_toolbox, pronto pra Nav2).
Se 20 → pipeline duplicado. 22 → Nav2 duplicado.

### 5.5. QoS = BEST_EFFORT

Todos os tópicos do pipeline são BEST_EFFORT. `ros2 topic hz` default
(Reliable) não recebe. Usar `scripts/tools/hz_measure.py`.

### 5.6. Foxy-specifics

- `ros2 topic echo --once` NÃO existe em Foxy. Usar `timeout N ros2 topic echo ... | grep -m1`.
- BT XML é `navigate_w_replanning_and_recovery.xml` (sem o prefixo `to_pose_`).
- robot_model_type = string `"differential"`, não namespace `nav2_amcl::...`.

---

## 6. Fixes aplicados no pipeline (não reverter)

Quatro fixes consolidados, todos no `launch/slam_pipeline_v2.sh` e
`src/voxel_decoder_cpp/`:

| # | Localização | Fix | Razão |
|---|---|---|---|
| 1 | `slam_pipeline_v2.sh:99` | Remap `/point_cloud2 → /point_cloud2_driver_dead` | Driver Python cria publisher fantasma que ninguém desliga |
| 2 | `voxel_decoder_node.cpp` | `frame_id = msg->frame_id` (era hardcoded) | TF inconsistente em scan_matcher |
| 3 | `voxel_decoder_node.cpp` | Sanity filter (rejeita coords >1000m) | Codigo morto mas inofensivo; pega bug intermitente |
| 4 | `slam_pipeline_v2.sh:158` | `concurrency_level:=4` no slicer | Single-thread saturava com sanity filter ativo |

Documentação completa de cada fix em `archive/tasks.md`.

---

## 7. Rede e identificação de máquinas

| Item | Valor |
|---|---|
| Robô Unitree (WebRTC) | `192.168.123.161` |
| Jetson Orin NX no robô | `192.168.123.18` |
| SSH Jetson | `ssh unitree@192.168.123.18` (senha padrão Unitree) |
| Notebook host | `jorgemetri-H110` |
| Interface notebook → robô | `enp1s0` (cabo) ou wlan (WiFi) |
| ROS_DOMAIN_ID | 42 |
| RMW | `rmw_cyclonedds_cpp` |

---

## 8. Imagens Docker

### 8.1. Estado atual

Imagens locais e remotas (Docker Hub: `mirandametri/unitree-go2-slam`):

| Tag | Arquitetura | Conteúdo | Estado |
|---|---|---|---|
| `offboard-cabo-nav2-validated` | x86_64 | Tudo + mapas + Nav2 validado | ✅ baseline final offboard |
| `stable-offboard` | x86_64 | Alias da acima | ✅ |
| `cpp_concurrency_fix` | x86_64 | 4 fixes, sem mapa | snapshot técnico |
| `onboard-jetson-v1` (futuro) | aarch64 | ARM nativo, mesmo stack | a construir |

### 8.2. Pull rápido (recuperação)

```bash
docker pull mirandametri/unitree-go2-slam:offboard-cabo-nav2-validated
docker run -it -d --name dev_nav2 --network host --privileged \
  mirandametri/unitree-go2-slam:offboard-cabo-nav2-validated \
  tail -f /dev/null
```

---

## 9. Roadmap

### 9.1. Concluído

- [x] Pipeline SLAM CPP funcional (`/scan` 7.5 Hz, drops=0)
- [x] Decoder customizado em C++ com wasmtime
- [x] Nav2 adaptado de Humble para Foxy
- [x] Bootstrap AMCL via `/initialpose` (resolve chicken-and-egg)
- [x] Goals autônomos validados no apartamento
- [x] Migração documentada offboard → onboard (planejada)
- [x] Backup multi-camada (Docker local + Hub + filesystem + git)

### 9.2. Em progresso

- [ ] Migração efetiva pra Jetson onboard
- [ ] Dockerfile.arm64 reproduzível
- [ ] Benchmark comparativo offboard vs onboard (Hz, jitter, p95)

### 9.3. Próximos

- [ ] Patrulha em loop com waypoints definidos
- [ ] Validação ampliada onboard (CPU, RAM, temperatura, throttling)
- [ ] Roteador WiFi 5/6 dedicado pro robô
- [ ] Detecção de pessoas / EPI (YOLO onboard)

### 9.4. Futuro distante

- [ ] Migração Foxy → Humble (ou Jazzy, ou Isaac ROS)
- [ ] LiDAR melhor (Livox Mid-360 se for pra ambiente industrial)
- [ ] CI/CD com build automático multi-arch

---

## 10. Filosofia de manutenção

### 10.1. Decisões versionadas

Mudanças em `config/nav2_params.yaml` ou `launch/*.sh` **sempre via commit
git com mensagem explicativa**. Não usar mais sufixos `.bak.X`.

Exemplo de mensagem boa:

```
config(nav2): inflation 0.25 → 0.20, scaling 2.5 → 3.0

Robo travava em corredor estreito (1m de passagem). Bordas pretas grossas
no costmap impediam controller de planejar trajetória. Reduzir inflation
desbloqueou passagem; aumentar scaling compensa pra evitar raspar parede.

Testado: goal corredor → sala (1.5m), passou sem trigger de recovery.
Ref: docs/handoffs/handoff_nav2_etapa6.md secao 11.
```

### 10.2. Handoffs como contratos

Cada sessão grande termina com um handoff em `docs/handoffs/`. Contém:
- Estado real do sistema (verificado, não suposto)
- Última coisa feita com sucesso
- Plano da próxima sessão
- Regras herdadas que não rediscutir

Handoffs são primeiro lugar a consultar quando volta após pausa.

### 10.3. Backups múltiplos

Não confiar em uma única camada. Estado validado vive em:

```
1. Imagem Docker local
2. Tag adicional (alias)
3. Docker Hub remoto
4. Filesystem do host (mapas/configs)
5. Repositório git (este aqui)
```

Quatro caminhos independentes pra recuperar.

---

## 11. Como contribuir / colaborar

(Se for compartilhar com outras pessoas)

1. Clone o repo
2. Leia `docs/architecture.md` e `docs/handoffs/` (mais recente primeiro)
3. Configure o ambiente seguindo `docs/tutorials/autonomous_navigation.md`
4. Para mudanças, branch a partir de `main`, PR com descrição clara
5. Cada mudança em config/launch deve ter justificativa em mensagem de commit

---

## 12. Licença e atribuição

(Definir depois — provavelmente MIT ou Apache-2.0)

Dependências externas notáveis:
- Unitree Go2 SDK
- ROS 2 Foxy (Open Robotics)
- Nav2 (Open Robotics)
- slam_toolbox (Steve Macenski)
- wasmtime (Bytecode Alliance)
- Decoder voxel original de [abizovnuralem/go2_ros2_sdk](https://github.com/abizovnuralem/go2_ros2_sdk)
