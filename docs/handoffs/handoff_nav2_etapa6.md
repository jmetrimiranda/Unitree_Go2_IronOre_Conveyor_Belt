# Handoff — Nav2 Etapa 6 (Pos-tentativa Nav2, estado limpo)

Data: 2026-04-13. Proxima sessao: regravar mapa maior + Nav2.

---

## 1. Estado real do sistema (verificado agora, nao suposicao)

| Item | Valor |
|------|-------|
| Container | `dev_nav2` (ID 6aaa755f8133), Up 19h |
| Imagem | `mirandametri/unitree-go2-slam:cpp_concurrency_fix` |
| Pipeline vivos | **0** (7 zombies — inofensivos, somem com restart do container) |
| Nav2 vivos | **0** (4 zombies — idem) |
| Robo | Ligado, em pe, app Unitree fechado (relatado pelo usuario) |

### Mapas presentes

| Caminho | Arquivos | Tamanho total | Dimensoes |
|---------|----------|--------------|-----------|
| `maps/mapa_corredor_apt_v2/` | .yaml .pgm .data .posegraph (4/4) | ~11.6 MB | 123x253 px = 6.15m x 12.65m @ 0.05m/pix |
| `maps/backup/mapa_nav2_v1.*` | .yaml .pgm .data .posegraph (4/4) | ~13.2 MB | 210x170 px (sessao anterior) |

Mapa v2 origin: `[-2.74, -2.33, 0]`. Caminhada foi curta (~1-2 min). Usuario quer regravar com area maior (~5x5m min) como v3.

### Arquivos Nav2 presentes

- `/go2_webrtc_ws/config/nav2_params.yaml` — 8803 bytes, criado 2026-04-12
- `/go2_webrtc_ws/launch/nav2_minimal.launch.py` — 5613 bytes, criado 2026-04-12

Ambos vivem DENTRO do container (nao na imagem). Se container for recriado a partir de `cpp_concurrency_fix`, eles se perdem. Preservar via `docker commit` antes de destruir.

---

## 2. O que aconteceu nesta sessao (cronologico)

1. **Pre-check offline** — container `cpp_concurrency_fix` confirmado com 4 fixes + arquivos Nav2 presentes. Decisao: manter container atual (Nav2 files custaram sessao inteira pra criar).
2. **Atualizacao check_commands.md** — correcao do filtro de zombies (`ps -eo pid,stat,cmd | grep -v ' Z'` em vez de `pgrep -af | grep -v defunct`), adicionado check 9 (frame_id /scan), secoes A/B/E/F novas, baseline atualizada.
3. **Atualizacao commands.md** — nota de pre-requisito, parametrizacao com `$MAP_NAME`, lifecycle check de 6 nos, secao "Fluxo Completo" adicionada.
4. **Pipeline SLAM subido** — driver validou na primeira tentativa ("Robot 0 validated and ready"). Check rapido 9/9 ✅: `/scan` 7.69 Hz, `/point_cloud2` 7.68 Hz, `/odom` 18.64 Hz, TF map→odom [0.007, -0.006, -0.377], 0 drops, concurrency=4, frame_id=base_link.
5. **Mapeamento** — usuario caminhou, mapa salvo como `mapa_corredor_apt_v2` (123x253 px, 4 arquivos). Caminhada curta, area coberta insuficiente pro Nav2.
6. **Tentativa Nav2 #1** — pipeline duplicou (20 processos em vez de 10). Causa: `docker exec -d` subiu segundo pipeline sem matar o primeiro.
7. **Tentativa Nav2 #2** — Nav2 tambem duplicou (processos map_server/amcl apareceram 2x).
8. **Limpeza completa** — SIGTERM em tudo (pipeline + Nav2). Resultado: 0 processos vivos, so zombies.

Resultado final: **estado limpo, pronto pra proxima sessao**.

---

## 3. Decisoes tomadas para proxima sessao (do usuario)

1. **Regravar mapa** cobrindo area maior (~5x5m min) → salvar como `mapa_corredor_apt_v3`
2. **Antes de subir Nav2**: matar SO o `slam_toolbox` (evitar conflito map→odom com AMCL). Manter driver + decoder + slicer + static_tf vivos.
3. **Verificar `ps | wc -l` antes de cada `docker exec -d`** — evitar duplicacao de pipeline/Nav2.
4. **Primeiro goal Nav2**: 50cm linha reta com usuario fisicamente ao lado do robo.

---

## 4. Decisoes herdadas (Etapa 3+, NAO rediscutir)

| Parametro | Valor | Razao |
|-----------|-------|-------|
| robot_model_type | `"differential"` (string Foxy) | Go2 max_vel_y=0 |
| Planner | `NavfnPlanner` | Battle-tested no Foxy, SmacPlanner2D tem bugs |
| Recoveries | `recoveries_server` (Spin/BackUp/Wait) | Foxy naming, sem AssistedTeleop |
| BT XML | `navigate_w_replanning_and_recovery.xml` | Nome Foxy do equivalente Humble |
| cmd_vel | remap `cmd_vel` → `cmd_vel_out` no controller_server | Driver consome `/cmd_vel_out` |
| max_vel_x | 0.3 m/s | Conservador pro primeiro teste |
| max_vel_y | 0.0 | Differential |
| max_vel_theta | 0.5 rad/s | Conservador |
| laser_max_range | 12.0 | Alinhado com slicer range_max |
| controller_frequency | 3.0 Hz | Default |
| footprint | `[[0.36,0.2],[0.36,-0.2],[-0.45,-0.2],[-0.45,0.2]]` | Retangular Go2 |
| frame_id /scan | `base_link` | Compativel com AMCL — validado |
| Modo walk/trot Go2 | Nada especial | Sport mode aceita /cmd_vel_out direto via api_id 1008 |

---

## 5. Licoes aprendidas hoje (criticas)

### Filtro de zombies
- **CERTO:** `docker exec dev_nav2 ps -eo pid,stat,cmd | grep -v ' Z' | grep -v grep`
- **ERRADO:** `pgrep -af ... | grep -v defunct` — a palavra "defunct" nao esta na cmdline do processo, so no output formatado do `ps`. `pgrep -af` mostra argumentos originais, nao o estado.

### Pipeline duplica facilmente
- `docker exec -d` nao verifica se ja existe pipeline rodando. SEMPRE rodar `ps | wc -l` antes de subir.
- Sintoma: 20 processos em vez de 10, taxas dobradas (~14 Hz).
- Prevencao: incluir no check_commands.md Secao A a verificacao pre-start.

### slam_toolbox + AMCL conflitam
- Ambos publicam TF `map→odom`. Se rodarem simultaneamente, TF oscila.
- Solucao: matar slam_toolbox antes de subir Nav2. Manter o resto do pipeline (driver + decoder + slicer + static_tf) pra AMCL ter `/scan` e `/odom`.

### TF map→odom Z=-0.377
- Conhecido desde Etapa 1. Causa: static TF `base_link→utlidar_lidar` com z=0.08 (script) vs z=-0.047 (URDF). Nao impede Nav2 2D (AMCL usa scan 2D). Corrigir depois se localizacao degradar.

---

## 6. Plano de execucao proxima sessao (12 passos)

### Fase 1 — Preparacao
1. Ler este handoff + check_commands.md + commands.md
2. `check_commands.md` Secao A → confirmar LIMPO (ou recriar container se necessario)
3. Backup `mapa_corredor_apt_v2` pra `maps/backup/`

### Fase 2 — Mapeamento (mapa v3)
4. Subir pipeline (`commands.md` "Subir Pipeline Background")
5. `check_commands.md` Secao C → confirmar 9/9 ✅
6. Usuario abre RViz (Fixed Frame: map, /map Volatile, /scan Best Effort)
7. Usuario caminha ~3-4 min cobrindo >= 5x5m, fechando loop, ~0.3 m/s, pausa 2s antes de curvas
8. Salvar mapa como `mapa_corredor_apt_v3` (`commands.md` "Salvar Mapa Novo")

### Fase 3 — Nav2
9. **Matar SO slam_toolbox**: `docker exec dev_nav2 bash -c "pkill -15 -f slam_toolbox 2>/dev/null; sleep 3"`
10. **Verificar que driver/decoder/slicer/static_tf ainda vivos** (8 processos = 4 pares)
11. Subir Nav2 (`commands.md` "Subir Nav2" com MAP_NAME=mapa_corredor_apt_v3)
12. Verificar lifecycle 6 nos: todos `active [3]`

### Fase 4 — Teste fisico
13. Usuario: 2D Pose Estimate no RViz
14. Esperar AMCL convergir (particle cloud pequena)
15. Nav2 Goal: 50cm linha reta → 1m → 2m → curva
16. Monitorar `/cmd_vel_out` em paralelo

### Fase 5 — Persistencia (apos sucesso)
17. `docker commit dev_nav2 mirandametri/unitree-go2-slam:nav2-working`
18. `docker push mirandametri/unitree-go2-slam:nav2-working &`

---

## 7. Arquivos de referencia no host

| Arquivo | Descricao |
|---------|-----------|
| `/home/jorgemetri/unitree_go2_edu/check_commands.md` | 9 validacoes + diagnostico + baseline |
| `/home/jorgemetri/unitree_go2_edu/commands.md` | Manual de operacao com $MAP_NAME |
| `/home/jorgemetri/unitree_go2_edu/handoff_nav2_etapa5.md` | Handoff anterior (dry run Nav2) |
| `/home/jorgemetri/unitree_go2_edu/handoff_nav2_etapa6.md` | Este arquivo |
| `/home/jorgemetri/unitree_go2_edu/tasks.md` | Log historico de tasks |
| `/home/jorgemetri/unitree_go2_edu/plan.md` | Plano original de debug |
| `/home/jorgemetri/unitree_go2_edu/check.md` | Checklist detalhada (Etapa 0-4) |

---

## 8. Arquivos no container (/go2_webrtc_ws/)

| Caminho | Descricao | Tamanho |
|---------|-----------|---------|
| `config/nav2_params.yaml` | Nav2 params Foxy-compatible | 8803 B |
| `launch/nav2_minimal.launch.py` | Nav2 launch standalone | 5613 B |
| `maps/mapa_corredor_apt_v2/` | Mapa curto desta sessao (4 arquivos) | ~11.6 MB |
| `maps/backup/mapa_nav2_v1.*` | Mapa antigo backupado (4 arquivos) | ~13.2 MB |
| `slam_pipeline_v2.sh` | Script pipeline com 4 fixes | — |
| `src/voxel_decoder_cpp/src/voxel_decoder_node.cpp` | Decoder com sanity filter + frame_id fix | — |
| `mapper_params_online_async.yaml` | Params do slam_toolbox | — |

**ATENCAO:** arquivos Nav2 (config + launch) vivem SO no container, nao na imagem `cpp_concurrency_fix`. Nao destruir container sem `docker commit`.

---

## 9. Regras operacionais criticas

1. **NUNCA SIGKILL no go2_driver_node** — sempre SIGTERM (`pkill -15`) + esperar 60s antes de re-subir. SIGKILL deixa sessao WebRTC stale em 192.168.123.161.
2. **App Unitree FECHADO** durante qualquer operacao com pipeline/Nav2.
3. **Setup bash obrigatorio** em cada shell novo dentro do container:
   ```bash
   source /env_ros2.sh
   export LD_LIBRARY_PATH=/opt/wasmtime/lib:$LD_LIBRARY_PATH
   ```
4. **Verificar processos antes de subir qualquer coisa** — `ps -eo pid,stat,cmd | grep -v ' Z' | wc -l` deve ser 0 (pipeline) ou 8 (pipeline sem slam_toolbox, antes de Nav2).
5. **Repo `~/Desktop/git_repositories/go2_ros2_sdk/`** eh READ-ONLY.
6. **QoS**: todos os topicos do pipeline sao BEST_EFFORT. Usar `/tmp/hz_measure.py` (nao `ros2 topic hz`).
7. **Foxy**: `ros2 topic echo --once` NAO existe. Usar `timeout N ros2 topic echo ... | grep -m1`.

---

## 10. Rede

| Item | Valor |
|------|-------|
| Robo WebRTC | 192.168.123.161 |
| SSH robo (raro) | `ssh unitree@192.168.123.18` senha `123` |
| Host | jorgemetri-H110, interface enp1s0 |
| ROS_DOMAIN_ID | 42 |
| RMW | rmw_cyclonedds_cpp |

---

## 11. Progresso Nav2 (sessao 2026-04-13 noite)

### Goals Nav2 validados
1. 50cm linha reta (comodo) — SUCESSO ✅
2. ~1m linha reta (comodo) — SUCESSO ✅
3. ~1m pro corredor — TRAVOU (inflation 0.55 bloqueando)

### Fixes aplicados no local_costmap (em ordem)
1. inflation_radius: 0.55 → 0.25 (passou a configurar corredor)
2. obstacle_max_range: 11.5 → 3.0 (reduz fantasmas)
3. raytrace_max_range: 12.0 → 3.5 (deve ser ≥ obstacle_max_range)
4. mark_threshold: 0 → 2 (precisa 2 hits verticais)
5. cost_scaling_factor: 3.0 → 2.5 (gradiente mais suave)

### Backups
- /go2_webrtc_ws/config/nav2_params.yaml.bak.infl055
- /go2_webrtc_ws/config/nav2_params.yaml.bak.infl025

### Pendente proxima sessao
- Validar se fix 2 resolveu fantasmas (RViz precisa reiniciar)
- Testar goal pro corredor
- Se passar: incrementar pra goals mais longos
- Apos sequencia OK: docker commit nav2-working

### Licao operacional
- cmd_vel_out logs em: /tmp/cmd_vel_out.log, _2.log, _3.log
- Nav2 logs em: /tmp/nav2.log, _v2.log, _v3.log (incrementa a cada relaunch)
