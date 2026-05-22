# Go2 EDU — Comandos de Check / Validacao

Rodar estes comandos **apos subir o pipeline** para validar que tudo esta saudavel.

---

## A — Limpeza de processos antes do check

### Matar tudo (SIGTERM graceful)

```bash
docker exec dev_nav2 bash -c "pkill -15 -f \
  'go2_driver|voxel_decoder|pointcloud_to_laser|slam_toolbox|static_transform' \
  2>/dev/null; sleep 5"
```

### Confirmar que matou (esperado: LIMPO ou so zombies)

```bash
docker exec dev_nav2 ps -eo pid,stat,cmd | \
  grep -E 'go2_driver|voxel_decoder|slam_toolbox|static_transform|pointcloud_to_laser' | \
  grep -v ' Z' | grep -v grep || echo "LIMPO"
```

### Se NAO ficou limpo: escalar pra SIGKILL nos nos auxiliares

```bash
# Auxiliares podem receber SIGKILL
docker exec dev_nav2 bash -c "pkill -9 -f \
  'voxel_decoder|pointcloud_to_laser|slam_toolbox|static_transform' \
  2>/dev/null; sleep 3"

# Driver SEMPRE SIGTERM + esperar 60s (sessao WebRTC no robo)
docker exec dev_nav2 bash -c "pkill -15 -f 'go2_driver' 2>/dev/null"
echo "Aguardando 60s pra sessao WebRTC expirar no robo..."
sleep 60
```

**REGRA:** NUNCA `pkill -9` no `go2_driver_node`. SIGKILL deixa sessao WebRTC stale em `192.168.123.161` e o proximo handshake falha.

**NOTA sobre zombies:** depois do SIGTERM/SIGKILL, processos podem
aparecer como "zombies" (STAT=Z, marcados `<defunct>`). Isso é normal
no container `dev_nav2` porque o init é `tail -f /dev/null`, que não
faz `wait()` pra reapeá-los. Zombies não consomem CPU/memória/portas
e somem quando o container morre. O filtro `grep -v ' Z'` exclui eles
da contagem.

**Por que `pgrep -af | grep -v defunct` NÃO funciona:** `pgrep -af`
mostra a command line do processo, que não contém a palavra "defunct".
Use `ps -eo pid,stat,cmd` que expõe o STAT explicitamente.

---

## B — Subir pipeline (referencia rapida)

```bash
docker exec dev_nav2 bash -c "rm -f /tmp/pipeline.log"
docker exec -d dev_nav2 bash -c "source /env_ros2.sh && \
  export LD_LIBRARY_PATH=/opt/wasmtime/lib:\$LD_LIBRARY_PATH && \
  bash /go2_webrtc_ws/slam_pipeline_v2.sh cpp > /tmp/pipeline.log 2>&1"
echo "Aguardando 30s pro pipeline estabilizar..."
sleep 30
```

Se `Failed to complete encrypted handshake`: SIGTERM (Secao A), esperar 60s, re-subir. Maximo 2 tentativas antes de pedir usuario fechar/reabrir app Unitree.

---

## C — Check rapido (9 validacoes, copiar e colar tudo de uma vez)

```bash
echo "=== 1. Driver validado? ==="
docker exec dev_nav2 grep -E "validated and ready|Failed to complete" /tmp/pipeline.log | tail -5

echo ""
echo "=== 2. Processos rodando (esperado: 10 = 5 pares) ==="
docker exec dev_nav2 ps -eo pid,stat,cmd | \
  grep -E 'go2_driver|voxel_decoder|slam_toolbox|static_transform|pointcloud_to_laser' | \
  grep -v ' Z' | grep -v grep


echo ""
echo "=== 3. /scan Hz (esperado 7.0-7.6) ==="
docker exec dev_nav2 bash -c "source /env_ros2.sh && python3 /tmp/hz_measure.py /scan sensor_msgs/msg/LaserScan 15 2>&1 | grep '/scan:'"

echo ""
echo "=== 4. /point_cloud2 Hz (esperado 7.5-7.7) ==="
docker exec dev_nav2 bash -c "source /env_ros2.sh && python3 /tmp/hz_measure.py /point_cloud2 sensor_msgs/msg/PointCloud2 10 2>&1 | grep '/point_cloud2:'"

echo ""
echo "=== 5. /odom Hz (esperado ~18) ==="
docker exec dev_nav2 bash -c "source /env_ros2.sh && python3 /tmp/hz_measure.py /odom nav_msgs/msg/Odometry 10 2>&1 | grep '/odom:'"

echo ""
echo "=== 6. TF map->odom (X,Y proximos de 0) ==="
docker exec dev_nav2 bash -c "source /env_ros2.sh && timeout 5 ros2 run tf2_ros tf2_echo map odom 2>&1 | grep 'Translation' | head -2"

echo ""
echo "=== 7. Drops sanity filter (esperado: 0) ==="
docker exec dev_nav2 grep -c "Dropping frame" /tmp/pipeline.log

echo ""
echo "=== 8. Concurrency no slicer (esperado: concurrency_level:=4) ==="
docker exec dev_nav2 ps -eo pid,stat,cmd | \
  grep 'pointcloud_to_laserscan' | grep 'concurrency_level' | \
  grep -v ' Z' | grep -v grep

echo ""
echo "=== 9. frame_id do /scan (esperado: base_link) ==="
docker exec dev_nav2 bash -c "source /env_ros2.sh && timeout 5 ros2 topic echo /scan sensor_msgs/msg/LaserScan 2>&1 | grep -m1 'frame_id'"
```

**IMPORTANTE:** checks 1 e 7 so funcionam quando o pipeline foi subido em modo background (com `> /tmp/pipeline.log`). Se subiu interativo, esses checks nao terao log para ler.

**NOTA Foxy:** `ros2 topic echo --once` NAO existe no Foxy. O check 9 usa `grep -m1` + timeout pra capturar a primeira mensagem e sair.

---

## D — Criterios de sucesso

| # | Metrica | Saudavel | Problema |
|---|---------|----------|----------|
| 1 | Driver | `Robot 0 validated and ready` | `Failed to complete encrypted handshake` |
| 2 | Processos | 10 (5 pares) | 20 = duplicado, <10 = falta no |
| 3 | `/scan` | 7.0-7.6 Hz | <5 Hz = gargalo, ~14 Hz = duplicado |
| 4 | `/point_cloud2` | 7.5-7.7 Hz | <5 Hz = problema no decoder |
| 5 | `/odom` | ~18 Hz | <10 Hz = problema no driver WebRTC |
| 6 | TF `map->odom` | X,Y entre -0.1 e 0.1 | Valores grandes = slam desalinhado |
| 7 | Drops | 0 | >0 = decoder produzindo frames com lixo |
| 8 | Concurrency | `concurrency_level:=4` na cmdline | Ausente = fix nao aplicado |
| 9 | frame_id `/scan` | `base_link` | Outro valor = static TF nao publicou |

---

## E — O que fazer se cada check falhar

| # | Sintoma | Causa provavel | Acao |
|---|---------|---------------|------|
| 1 | `Failed to complete encrypted handshake` | App Unitree aberto OU sessao WebRTC stale | Fechar app, SIGTERM (Secao A), esperar 60s, re-subir. Max 2x. |
| 1 | Nenhuma linha no log | Pipeline nao subiu ou log path errado | Verificar se `docker exec -d` rodou; checar `docker logs dev_nav2` |
| 2 | 20 processos | Pipeline duplicado | Matar tudo (Secao A), re-subir |
| 2 | <10 processos | No faltando | Checar `/tmp/pipeline.log` pra erros de launch do no ausente |
| 3 | `/scan` < 5 Hz | Concurrency nao ativo | Verificar linha 158 de `slam_pipeline_v2.sh`: deve ter `concurrency_level:=4` |
| 3 | `/scan` ~14 Hz | Pipeline duplicado | Matar tudo (Secao A), re-subir |
| 4 | `/point_cloud2` < 5 Hz | Decoder travou ou WASM nao carregou | Checar `LD_LIBRARY_PATH` inclui `/opt/wasmtime/lib`; checar log do decoder |
| 5 | `/odom` < 10 Hz | Driver WebRTC com problemas de rede | Verificar conectividade com `192.168.123.161`; ping + checar Wi-Fi |
| 6 | TF X ou Y > 0.5 | Slam desalinhado ou decoder cuspindo lixo | Checar drops (check 7); se 0 drops, problema novo — parar e investigar |
| 6 | TF Z = -0.38 | Conhecido: offset do static TF LiDAR (z=0.08 vs URDF z=-0.047) | Nao impede Nav2 2D. Corrigir depois se localizacao degradar |
| 7 | Drops > 0 | Decoder WASM produzindo posicoes absurdas | Normal em movimento se raro (<1%); preocupante se >5% dos frames |
| 8 | `concurrency_level` ausente | Script nao carregou o fix | Editar `slam_pipeline_v2.sh:158`: trocar `:=1` por `:=4`, re-subir pipeline |
| 9 | frame_id != `base_link` | `static_transform_publisher` nao subiu | Verificar check 2: deve ter par `static_transform_publisher` nos processos |
| 9 | Timeout sem output | QoS mismatch (Reliable vs Best Effort) | Normal no Foxy — `ros2 topic echo` default eh Reliable. Confirmar visualmente no RViz |

---

## F — Baseline de referencia

| Metrica | Valor |
|---------|-------|
| `/scan` | 7.69 Hz |
| `/point_cloud2` | 7.68 Hz |
| `/odom` | 18.64 Hz |
| TF `map->odom` | `[0.007, -0.006, -0.377]` |
| Drops | 0 |
| Concurrency | 4 |
| frame_id `/scan` | `base_link` |
| Data | 2026-04-13 |
| Container | `dev_nav2` (imagem `cpp_concurrency_fix`) |

### Baseline anterior (2026-04-12, imagem map-complete)

| Metrica | Valor |
|---------|-------|
| `/scan` | 7.12 Hz |
| `/point_cloud2` | 7.68 Hz |
| `/odom` | 18.69 Hz |
| TF `map->odom` | `[-0.008, -0.000, -0.019]` |
| Drops | 0 |
| Concurrency | 4 |

---

## Checks individuais (referencia)

### Container esta rodando?

```bash
docker ps | grep dev_nav2
```

### Fixes presentes na imagem?

```bash
docker exec dev_nav2 grep -n "point_cloud2_driver_dead" /go2_webrtc_ws/slam_pipeline_v2.sh
docker exec dev_nav2 grep -n "concurrency_level" /go2_webrtc_ws/slam_pipeline_v2.sh
docker exec dev_nav2 grep -n "Dropping frame" /go2_webrtc_ws/src/voxel_decoder_cpp/src/voxel_decoder_node.cpp
docker exec dev_nav2 grep -n "msg->frame_id" /go2_webrtc_ws/src/voxel_decoder_cpp/src/voxel_decoder_node.cpp
```

### Medir Hz individual

```bash
docker exec dev_nav2 bash -c "source /env_ros2.sh && python3 /tmp/hz_measure.py /scan sensor_msgs/msg/LaserScan 15"
```

### Processos zombie vs vivos?

```bash
docker exec dev_nav2 ps -eo pid,stat,comm | grep -E 'go2_driver|voxel|slam|static|pointcloud'
```

STAT=Z = zombie (inofensivo, ignorar). STAT=S ou R = vivo.
