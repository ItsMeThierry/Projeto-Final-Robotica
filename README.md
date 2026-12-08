# Projeto Final de Robótica

## 1. Instalação e Build

Conceda as permissões dos scripts para fazer a build da arena, do robô e rodar o Nav2:

```bash
chmod +x build_arena.sh build_robot.sh run_nav2.sh
```

Execute os scripts de build na raiz do workspace:

```bash
./build_arena.sh
./build_robot.sh
source install/setup.bash
```

## 2. Como rodar tudo (Nav2 + Mapa Salvo + Desafio)

Abra **3 terminais** na raiz do projeto (lembre-se de rodar `source /opt/ros/humble/setup.bash && source install/setup.bash` em cada novo terminal, se necessário).

### Terminal 1 — Arena (Gazebo + Avaliador + RViz)

```bash
ros2 launch warehouse_task_challenge arena.launch.py robot_name:=robo-vasco verbose:=true
```

### Terminal 2 — Robô (sem SLAM, pois usaremos o mapa salvo com Nav2)

```bash
ros2 launch robo-vasco spawn.launch.py use_slam:=false
```

### Terminal 3 — Nav2 + Planejador + Ponte Nav2 + Detector de Obstáculos

```bash
ros2 launch robo-vasco challenge.launch.py
```

Esse launch inicia automaticamente:
- **Nav2** (`nav2_bringup`) com o mapa salvo em `maps/warehouse_map.yaml`.
- `planner_node`: chama `/challenge04/start`, calcula a rota ótima, envia `submit_plan`, despacha `navigate`/`complete` e faz o replanejamento dinâmico (`replan_ack`).
- `navegation_bridge`: publica a pose inicial `(0, 0)` no `/initialpose` para o AMCL e converte os comandos `navigate` de `/challenge04/commands` em metas `NavigateToPose` para o Nav2.
- `obstacle_handler`: monitora `/scan`, faz a ponte de `/cmd_vel` (Nav2) para `/diff_cont/cmd_vel_unstamped` (robô) e aplica parada de emergência se um obstáculo estiver a menos de `0.65 m`.

## 3. Comandos úteis de diagnóstico

```bash
ros2 topic echo /challenge04/events
ros2 topic echo /challenge04/score
ros2 service call /challenge04/get_score std_srvs/srv/Trigger "{}"
```
