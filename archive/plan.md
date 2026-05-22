# Go2 EDU — Debug "Mapa não cresce ao andar"

## CONTEXTO

CPP mode está funcional (`cpp-remap-fix` commit salvo):
- `/scan` 7.38–7.68 Hz
- `/map` 0.20 Hz
- MessageFilter drops = 0

Mas ao mapear andando, surgiram 3 sintomas residuais:
1. Mapa não cresce visualmente no RViz quando o robô se move pelo ambiente
2. TF `map→odom` tem Z = -0.380m (anormal para mapa 2D — sintoma de desalinhamento de frames)
3. `static_transform_publisher base_link→utlidar_lidar` no script com `x=0.289 y=0 z=0.08`, sem rotação

### Correção de premissa do briefing

O prompt diz que o static TF está em `x=0 y=0 z=0.08` e que `minimum_travel_distance` pode estar "alto".
Na realidade, lendo os arquivos do container:
- [slam_pipeline_v2.sh:127](/go2_webrtc_ws/slam_pipeline_v2.sh#L127) publica `0.289 0.0 0.08 0.0 0.0 0.0 base_link utlidar_lidar` (x já está correto; suspeita recai sobre Z e rotação)
- [mapper_params_online_async.yaml](/go2_webrtc_ws/mapper_params_online_async.yaml) já tem `minimum_travel_distance: 0.2` (não é o problema principal)

Isto REDIRECIONA o foco para: (a) odometria do WebRTC driver, (b) Z + rotação do static TF do LiDAR, (c) sanity dos outros campos do YAML.

### Ambiente

- Container: `dev_nav2` (sem volume mounts — tudo vive dentro do container)
- Setup: `source /env_ros2.sh && export LD_LIBRARY_PATH=/opt/wasmtime/lib:$LD_LIBRARY_PATH`
- Pipeline: `bash /go2_webrtc_ws/slam_pipeline_v2.sh cpp`
- Hz em BEST_EFFORT: `/tmp/hz_measure.py` (já existe)

---

## PROTOCOLO

- PERGUNTE ANTES de: reiniciar container, editar YAML do SLAM, qualquer ação física no robô
- PARE E REPORTE quando: causa raiz identificada, 10 iterações sem progresso, ou precisar o usuário andar
- Atualize este arquivo após cada passo com medições reais
- Ao final, nova entrada em `tasks.md` (não apagar a anterior)

---

## HIPÓTESES

| # | Hipótese | Evidência a buscar |
|---|---------|-------------------|
| H1 | Odometria do WebRTC driver não integra deslocamento real | `/odom` position.x/y não muda quando robô anda 2m |
| H2 | Static TF `base_link→utlidar_lidar` com Z errado ou sem rotação causa filtragem errada do slicer (scans inconsistentes) | Comparar script (z=0.08, rpy=0) com URDF (z=-0.046825, pitch=2.8782 rad ≈ 165°) |
| H3 | Z=-0.38 do `map→odom` é herdado do desalinhamento do LiDAR, que o scan matcher tenta compensar empurrando o mapa para baixo | TF map→odom após fix do static TF |
| H4 | Algum parâmetro do YAML (max_laser_range, correlation_search_space, response_expansion) degrada scan matching em movimento | Auditoria do YAML |

---

## PASSO 1 — Diagnosticar odometria

### 1a. Robô PARADO (Claude Code executa)

- [x] Subir pipeline CPP mode
- [ ] Rodar 20s com robô parado e capturar:
  - `ros2 topic hz /odom` (esperado ~18 Hz)
  - `ros2 topic echo /odom --field pose.pose.position` (3 amostras espaçadas ~5s)
  - `tf2_echo odom base_link` (2 amostras espaçadas ~5s)
  - `tf2_echo base_link utlidar_lidar` (1 amostra — confirmar valores do script)
- [ ] Registrar se `/odom` e `odom→base_link` ficam estáveis (esperado) ou driftam

#### Resultados 1a

_(a preencher)_

### 1b. Robô ANDANDO (usuário executa ~2m)

- [ ] Pedir usuário andar ~2 metros
- [ ] Capturar `ros2 topic echo /odom --field pose.pose.position` durante a caminhada
- [ ] Teste decisivo: x/y mudam significativamente?

#### Resultados 1b

_(a preencher)_

---

## PASSO 2 — Analisar TF do LiDAR

- [ ] Ler linha do `static_transform_publisher` em `slam_pipeline_v2.sh`
- [ ] Extrair valores do joint `base_link → radar` (ou equivalente) dos URDFs em `/go2_webrtc_ws/src/go2_ros2_sdk/go2_robot_sdk/urdf/`
- [ ] Documentar discrepância: script atual vs URDF vs `abizovnuralem/go2_ros2_sdk`
- [ ] NÃO editar ainda

### Descoberta preliminar (antes de rodar o passo)

URDF `go2.urdf` linha do `radar_joint`:
```
xyz="0.28945 0 -0.046825"
rpy="0 2.8782 0"
```
Script: `0.289 0.0 0.08 0.0 0.0 0.0 base_link utlidar_lidar`

Deltas:
- **X**: 0.289 vs 0.28945 → OK (±0.5mm)
- **Y**: 0 vs 0 → OK
- **Z**: 0.08 vs -0.046825 → **diff de 12.68 cm** (script está 12.68cm acima da posição real)
- **Pitch**: 0 vs 2.8782 rad (≈164.91°) → **LiDAR estaria quase invertido no URDF**

Ressalva: o URDF usa o link `radar`, enquanto o script e o driver usam `utlidar_lidar`. Pode haver conversão interna no driver. Confirmar no Passo 2 que frame é publicado pelo driver e se o rpy=2.8782 é apenas para orientação de mesh visual e não para dados do scan.

---

## PASSO 3 — Auditar parâmetros do slam_toolbox

Extrair de [mapper_params_online_async.yaml](/go2_webrtc_ws/mapper_params_online_async.yaml):

| Parâmetro | Valor (lido) | Comentário |
|-----------|-------------|-----------|
| minimum_travel_distance | 0.2 | já baixo — não é o bottleneck |
| minimum_travel_heading | 0.5 rad (~28°) | razoável |
| minimum_time_interval | 0.0 | sem throttle temporal |
| resolution | 0.05 | 5cm/célula |
| map_update_interval | 5.0s | normal |
| transform_publish_period | 0.02s | 50Hz |
| mode | mapping | correto |
| use_scan_matching | true | |
| use_scan_barycenter | true | |
| max_laser_range | 12.0 | coerente com slicer (range_max=12) |

Conclusão preliminar: YAML parece razoável. O problema não é travel distance — reforça foco em odom e TF.

---

## PASSO 4 — Propor fixes (sem aplicar)

_(a preencher após Passos 1-3)_

Candidatos em ordem de prioridade:

1. Corrigir Z/pitch do `static_transform_publisher base_link→utlidar_lidar` conforme URDF — se H2 confirmar
2. Investigar driver WebRTC / `/odom` — se H1 confirmar
3. Tuning de `correlation_search_space_dimension` ou `use_response_expansion` — último recurso

---

## PASSO 5 — Aplicar fix e validar

### Baseline CPP (pré-fix) — 2026-04-10

Pipeline CPP rodando, robô parado:
- `/odom`: 18.72 Hz, pose estável `x=0.667, y=2.057, z=0.382` (drift <1cm em 12s — normal)
- `odom→base_link` TF: `[0.669, 2.046, 0.382]` (z=+0.382 = altura do corpo acima do chão)
- `base_link→utlidar_lidar` TF: `[0.289, 0, 0.080]` (static do script)
- `/point_cloud2` frame_id observado: **`utlidar_lidar`** ✓ (bug confirmado em produção)
- `/scan`: 7.24 Hz ✓
- `/map`: 0.20 Hz ✓
- **`map→odom` TF**: `[-0.635, 0.276, -0.391]` — **Z=-0.391 ≈ -(base_link z em odom) = -0.382**

Interpretação: o Z=-0.391 em `map→odom` é a compensação que o slam_toolbox faz porque os scans chegam em coordenadas odom absolutas mas rotulados como `utlidar_lidar` (offset constante do base_link). O slam_toolbox acaba pisando no próprio rabo e compensa no map→odom. Confirma o bug.

### Opção A aplicada

- Backup: `voxel_decoder_node.cpp.bak.prefix`
- Edit: `cloud_msg->header.frame_id = msg->frame_id;` (era `"utlidar_lidar"`)
- Rebuild: _(a preencher)_
- Pós-fix /scan hz: _(a preencher)_
- Pós-fix map→odom TF: _(a preencher)_
- Teste caminhando: _(a preencher)_

Protocolo:
- Backup do arquivo modificado (`.bak.premapfix`)
- Mudança mínima
- Reiniciar pipeline
- Pedir usuário andar ~3m
- Observar mapa no RViz
- Medir `tf2_echo map odom` (esperado Z ≈ 0)

---

## PASSO 6 — Finalização

- [ ] Atualizar `tasks.md` com nova entrada
- [ ] Instruir usuário a rodar docker commit no host com tag `cpp-mapping-fix`
