# Go2 EDU — Comandos de Operacao

> **PRE-REQUISITO:** Antes de executar qualquer comando deste arquivo,
> execute o `check_commands.md` para validar que o estado do container
> e do pipeline esta saudavel. Este arquivo assume estado limpo
> (Secao A do check_commands.md retornou "LIMPO") ou pipeline rodando
> validado (9/9 checks ✅).
>
> **Ordem de uso:**
> 1. `check_commands.md` Secao A → confirmar limpo
> 2. `commands.md` "Subir Pipeline" → subir
> 3. `check_commands.md` Secao C → validar 9/9
> 4. `commands.md` "Salvar Mapa" / "Subir Nav2" → operar

---

## Subir Pipeline SLAM (CPP Mode) — Interativo

### Terminal 1 — Pipeline

```bash
docker exec -it dev_nav2 bash
source /env_ros2.sh
export LD_LIBRARY_PATH=/opt/wasmtime/lib:$LD_LIBRARY_PATH
bash /go2_webrtc_ws/slam_pipeline_v2.sh cpp
```

Aguardar `Robot 0 validated and ready` (~10-15s).

Se aparecer `Failed to complete encrypted handshake`:
1. Ctrl+C
2. Esperar 60s (sessao WebRTC expira no robo)
3. Rodar novamente `bash /go2_webrtc_ws/slam_pipeline_v2.sh cpp`

### Terminal 2 — RViz

```bash
docker exec -it dev_nav2 bash
source /env_ros2.sh
rviz2
```

Configurar no RViz:
- Fixed Frame: `map`
- Add -> Map -> topic `/map` -> Durability: **Volatile**
- Add -> LaserScan -> topic `/scan` -> Reliability: **Best Effort**

**Nota:** RViz NAO precisa do `export LD_LIBRARY_PATH`.

---

## Subir Pipeline SLAM — Background (via host)

**Pre-requisito:** estado limpo (rodar Secao A do check_commands.md).

```bash
# Limpa log antigo
docker exec dev_nav2 bash -c "rm -f /tmp/pipeline.log"

# Sobe pipeline em background
docker exec -d dev_nav2 bash -c "source /env_ros2.sh && \
  export LD_LIBRARY_PATH=/opt/wasmtime/lib:\$LD_LIBRARY_PATH && \
  bash /go2_webrtc_ws/slam_pipeline_v2.sh cpp > /tmp/pipeline.log 2>&1"

# Aguardar estabilizacao
echo "Aguardando 30s pro pipeline estabilizar..."
sleep 30
```

Depois rode o **check_commands.md Secao C** para validar 9/9.

---

## Parar Pipeline (graceful)

```bash
# SIGTERM em todos os nos
docker exec dev_nav2 bash -c "pkill -15 -f \
  'go2_driver|voxel_decoder|pointcloud_to_laser|slam_toolbox|static_transform' \
  2>/dev/null; sleep 5"

# Confirmar que matou (filtro de zombies — STAT=Z sao inofensivos)
docker exec dev_nav2 ps -eo pid,stat,cmd | \
  grep -E 'go2_driver|voxel_decoder|slam_toolbox|static_transform|pointcloud_to_laser' | \
  grep -v ' Z' | grep -v grep || echo "LIMPO"
```

Esperado: "LIMPO" (ou so zombies, que nao aparecem com este filtro).

Se NAO ficou limpo, ver `check_commands.md` Secao A para escalar
pra SIGKILL nos auxiliares (driver SEMPRE SIGTERM + 60s).

**NUNCA `pkill -9` no `go2_driver_node`** — SIGKILL deixa sessao
WebRTC stale no robo (192.168.123.161). Sempre SIGTERM (-15) +
esperar 60s antes de re-subir.

---

## Salvar Mapa (com pipeline rodando)

```bash
# Salva como pgm + yaml (para Nav2)
docker exec dev_nav2 bash -c 'source /env_ros2.sh && ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: {data: \"/go2_webrtc_ws/maps/NOME_DO_MAPA/NOME_DO_MAPA\"}}"'

# Serializa pose graph (backup para continuar mapeando depois)
docker exec dev_nav2 bash -c 'source /env_ros2.sh && ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: \"/go2_webrtc_ws/maps/NOME_DO_MAPA/NOME_DO_MAPA\"}"'
```

Gera 4 arquivos: `.yaml`, `.pgm`, `.data`, `.posegraph`

---

## Salvar Mapa Novo (durante caminhada de mapeamento)

Pre-requisito: pipeline SLAM rodando (validado via check_commands.md
Secao C, 9/9 ✅) + caminhada concluida.

Define o nome do mapa primeiro:

```bash
export MAP_NAME=mapa_corredor_apt_v2  # MUDA PARA O NOME DESEJADO
```

Ai roda a sequencia:

```bash
# 1. Cria diretorio
docker exec dev_nav2 mkdir -p /go2_webrtc_ws/maps/$MAP_NAME

# 2. Salva pgm + yaml (Nav2 usa estes)
docker exec dev_nav2 bash -c "source /env_ros2.sh && \
  ros2 service call /slam_toolbox/save_map \
  slam_toolbox/srv/SaveMap \
  \"{name: {data: \\\"/go2_webrtc_ws/maps/$MAP_NAME/$MAP_NAME\\\"}}\""

# 3. Serializa pose graph (continuar mapeando depois)
docker exec dev_nav2 bash -c "source /env_ros2.sh && \
  ros2 service call /slam_toolbox/serialize_map \
  slam_toolbox/srv/SerializePoseGraph \
  \"{filename: \\\"/go2_webrtc_ws/maps/$MAP_NAME/$MAP_NAME\\\"}\""

# 4. Confirmar 4 arquivos criados
docker exec dev_nav2 ls -la /go2_webrtc_ws/maps/$MAP_NAME/

# 5. Mostrar dimensoes
docker exec dev_nav2 cat /go2_webrtc_ws/maps/$MAP_NAME/$MAP_NAME.yaml
```

Esperado: 4 arquivos (`.yaml`, `.pgm`, `.data`, `.posegraph`).

**IMPORTANTE:** NAO matar slam_toolbox antes de salvar — services
so funcionam com ele vivo.

**ATENCAO:** o `export MAP_NAME` vale so pra shell atual. Se abrir novo
terminal, refaz o export.

---

## Subir Nav2 (Autonomous Navigation)

Pre-requisito:
- pipeline SLAM rodando (validado)
- mapa salvo
- app Unitree desconectado
- robo em pe, espaco livre >= 3x3m

Define qual mapa usar:

```bash
export MAP_NAME=mapa_corredor_apt_v2
```

Sobe Nav2:

```bash
docker exec -d dev_nav2 bash -c "source /env_ros2.sh && \
  ros2 launch /go2_webrtc_ws/launch/nav2_minimal.launch.py \
  map:=/go2_webrtc_ws/maps/$MAP_NAME/$MAP_NAME.yaml \
  > /tmp/nav2.log 2>&1"

echo "Aguardando 20s pra Nav2 ativar lifecycle..."
sleep 20

# Verificar lifecycle de TODOS os nos
docker exec dev_nav2 bash -c "source /env_ros2.sh && \
  for node in map_server amcl planner_server controller_server \
              recoveries_server bt_navigator; do
    state=\$(ros2 lifecycle get /\$node 2>&1 | tr -d '\n')
    echo \"\$node: \$state\"
  done"
```

Todos devem estar `active [3]`.

Se algum NAO em active, olha o log:

```bash
docker exec dev_nav2 tail -50 /tmp/nav2.log
```

### Parar Nav2

```bash
docker exec dev_nav2 bash -c "pkill -15 -f 'nav2_\|lifecycle_manager\|controller_server\|planner_server\|recoveries_server\|bt_navigator\|waypoint_follower\|map_server\|amcl' 2>/dev/null"
```

---

## Docker — Commit e Push

```bash
docker commit dev_nav2 mirandametri/unitree-go2-slam:TAG_AQUI
docker push mirandametri/unitree-go2-slam:TAG_AQUI
```

---

## Docker — Recriar Container

```bash
docker stop dev_nav2 && docker rm dev_nav2
docker run -it -d --name dev_nav2 \
    --network host --privileged \
    --restart unless-stopped \
    mirandametri/unitree-go2-slam:IMAGEM_AQUI \
    tail -f /dev/null
```

Imagens disponiveis:
- `nav2-working` — todos os fixes + mapa + Nav2 validado (quando existir)
- `map-complete` — todos os fixes + mapa `mapa_corredor_apt`
- `cpp_concurrency_fix` — todos os fixes, sem mapa

---

## Fluxo Completo de Mapeamento + Nav2 (referencia rapida)

Sequencia canonica para uma sessao completa:

### Fase 1 — Preparacao
1. Roda `check_commands.md` Secao A → confirma "LIMPO"
2. Liga o robo (espera ele levantar sozinho)
3. **FECHA o app Unitree no celular** (compete pela sessao WebRTC)

### Fase 2 — Mapeamento
4. Roda `commands.md` "Subir Pipeline" → aguarda 30s
5. Roda `check_commands.md` Secao C → confirma 9/9 ✅
6. Abre RViz: `docker exec -it dev_nav2 bash -c 'source /env_ros2.sh && rviz2'`
   - Fixed Frame: map
   - Add /map (Volatile)
   - Add /scan (Best Effort)
7. Caminha 3-4 min fechando loop (~0.3 m/s, pausa 2s antes de curvas)
8. Roda `commands.md` "Salvar Mapa Novo" com $MAP_NAME definido

### Fase 3 — Navegacao
9. Roda `commands.md` "Subir Nav2" com mesmo $MAP_NAME
10. No RViz: 2D Pose Estimate (clica e arrasta na posicao real)
11. Espera particle cloud (AMCL) convergir
12. Nav2 Goal: primeiro 50cm linha reta, depois incrementa
13. Monitora `ros2 topic echo /cmd_vel_out` em outro terminal

### Fase 4 — Persistencia (apos sucesso)
14. `docker commit dev_nav2 mirandametri/unitree-go2-slam:nav2-working`
15. `docker push mirandametri/unitree-go2-slam:nav2-working &`

---

## Warns Conhecidos (ignorar)

- `ddsi_udp_conn_write to udp/239.255.0.1:17901 failed` — erro de multicast do CycloneDDS. Inofensivo, DDS usa unicast como fallback. Enche o log mas nao afeta o pipeline.
- `New subscription discovered...incompatible QoS...RELIABILITY_QOS_POLICY` — alguem (RViz ou `ros2 topic hz`) tentou subscribar com Reliable num topico Best Effort. Usar `/tmp/hz_measure.py` para medir Hz.
- `positions[0..8]: 0.00 0.00 0.00` — print de debug do decoder, NAO e bug. Os bytes sao uint8 reinterpretados como float no log, mas o processamento real funciona corretamente.
