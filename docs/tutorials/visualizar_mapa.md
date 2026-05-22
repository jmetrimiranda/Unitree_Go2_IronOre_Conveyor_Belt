# Visualizar Mapa Salvo

> Pre-requisito: mapa ja salvo em `/go2_webrtc_ws/maps/$MAP_NAME/` dentro do container `dev_nav2` (4 arquivos: `.yaml`, `.pgm`, `.data`, `.posegraph`).

---

## 1. Copiar mapa pro host

```bash
export MAP_NAME=minha_casa  # MUDA PRO NOME DO SEU MAPA

mkdir -p ~/unitree_go2_edu/mapas_visualizacao
docker cp dev_nav2:/go2_webrtc_ws/maps/$MAP_NAME ~/unitree_go2_edu/mapas_visualizacao/
ls -la ~/unitree_go2_edu/mapas_visualizacao/$MAP_NAME/
```

Esperado: 4 arquivos copiados.

---

## 2. Abrir o PGM

```bash
xdg-open ~/unitree_go2_edu/mapas_visualizacao/$MAP_NAME/$MAP_NAME.pgm
```

Legenda:
- **Preto** = parede / obstaculo
- **Branco** = area livre
- **Cinza** = desconhecido / nao escaneado
