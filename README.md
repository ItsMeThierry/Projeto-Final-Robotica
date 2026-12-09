# Projeto Final de Robótica — Robo-Vasco (`warehouse_task_challenge`)

Este repositório contém a solução do grupo para o desafio logístico no ambiente **AWS RoboMaker Small Warehouse** utilizando **ROS 2 Humble**, **Gazebo Classic 11**, **Nav2** e planejamento de tarefas com replanejamento dinâmico.

---

## 1. Dependências e Instalação

### Pré-requisitos
- Ubuntu 22.04 + ROS 2 Humble
- Gazebo Classic 11 (`gazebo_ros_pkgs`)
- Nav2 (`ros-humble-nav2-bringup`)
- `robot_localization`, `slam_toolbox`, `ros2_control`, `diff_drive_controller`
- `nlohmann-json3-dev`

### Compilação

Conceda permissão aos scripts na raiz do workspace e compile os pacotes:

```bash
chmod +x build_arena.sh build_robot.sh run_nav2.sh
./build_arena.sh
./build_robot.sh
source install/setup.bash
```

---

## 2. Como Executar

Abra **2 terminais** na raiz do projeto (lembre-se de executar `source /opt/ros/humble/setup.bash && source install/setup.bash` em cada terminal, caso não esteja no seu `~/.bashrc`).

### Terminal 1 — Arena (Gazebo + Avaliador + RViz + Obstáculos Dinâmicos)

```bash
ros2 launch warehouse_task_challenge arena.launch.py robot_name:=robo-vasco verbose:=true
```

### Terminal 2 — Robô + Nav2 + Planejador + Ponte Nav2 + Detector de Obstáculos

```bash
ros2 launch robo-vasco challenge.launch.py
```

O `challenge.launch.py` inicia automaticamente:
1. **Spawn do robô** (`spawn.launch.py` com `use_slam:=false`, pois utilizamos o mapa salvo).
2. **Nav2** (`nav2_bringup`) após um atraso configurável (`nav2_delay:=5.0` s) carregando `maps/warehouse_map.yaml`.
3. **Nós do desafio**: `planner_node`, `navegation_bridge` e `obstacle_handler`.

### Comandos úteis de diagnóstico

```bash
ros2 topic echo /challenge04/events
ros2 topic echo /challenge04/score
ros2 service call /challenge04/get_score std_srvs/srv/Trigger "{}"
```

---

## 3. Papel de Cada Prática na Tarefa Final

- **Modelagem URDF:**
  A definição estrutural e cinemática do robô foi feita no arquivo `robo-vasco.urdf`, especificando o chassi, as rodas motorizadas, a roda boba, as dimensões físicas (para o cálculo de colisão e *footprint* no Nav2) e os *frames* de referência (`base_footprint`, `base_link`, `laser_frame`, etc.) que conectam toda a árvore de transformadas (`TF`).

- **Controle de movimento (Controle Teleoperado com `teleop_twist_keyboard` para o mapeamento manual do warehouse e Controle Diferencial):**
  O controle diferencial (`diff_drive_controller` / `diff_cont`) converte comandos de velocidade linear e angular (`geometry_msgs/msg/Twist`) recebidos em `/diff_cont/cmd_vel_unstamped` em velocidades individuais para as rodas esquerda e direita. Na etapa de preparação, o controle teleoperado via terminal (`teleop_twist_keyboard`) foi utilizado para dirigir o robô manualmente pelos corredores do galpão e gerar o mapa do ambiente; já na execução autônoma, o mesmo controlador diferencial recebe os comandos gerados pelo Nav2 (repassados pelo `obstacle_handler`).

- **Implementação de Sensores:**
  Foram integrados ao URDF os sensores simulados no Gazebo necessários para percepção e navegação: o **LiDAR 2D** (`/scan`), fundamental tanto para o mapeamento e localização (AMCL) quanto para a detecção de obstáculos estáticos e dinâmicos nos corredores; a **IMU** e o **GPS**, que fornecem medições de orientação, aceleração e posição sujeitas a ruído realista para alimentar a estimação de estados.

- **Estimação de estados com Filtro de Kalman:**
  Utilizando o pacote `robot_localization` (`ekf_node` configurado em `ekf.yaml`), o Filtro de Kalman Estendido (EKF) realiza a fusão sensorial entre a odometria das rodas, a IMU e os demais dados disponíveis. Isso reduz o impacto do ruído nos sensores e no movimento do robô, publicando uma estimativa contínua e suave da pose e da transformada `odom -> base_footprint` utilizada pelo Nav2.

- **Implementação do SLAM:**
  Com o `slam_toolbox` (`async_slam_toolbox_node`), o robô combinou as leituras do LiDAR 2D (`/scan`) com a odometria filtrada pelo EKF durante a navegação teleoperada para construir o mapa de ocupação do galpão (`maps/warehouse_map.yaml` e `maps/warehouse_map.pgm`). Esse mapa salvo serve como base para o `map_server` e o `AMCL` localizarem o robô e planejarem rotas livres de colisão durante o desafio autônomo.

---

## 4. Vídeo de Execução e Pontuação

![Vídeo de execução](video/challenge.mp4)

- **Pontuação obtida:** `29.36 / 30`
  - Planejamento e dependências: `8.0 / 8.0`
  - Eficiência de sequência: `5.0 / 5.0`
  - Execução das operações: `8.0 / 8.0`
  - Replanejamento dinâmico: `6.0 / 6.0`
  - Eficiência temporal: `2.36 / 8.0`

---

## 5. Principais Problemas Encontrados

- **Tempo de realização da tarefa (único critério abaixo da nota máxima):** embora o robô tenha atingido pontuação máxima em planejamento, eficiência de sequência, execução e replanejamento dinâmico, o critério de **eficiência temporal** não atingiu a nota máxima devido ao tempo gasto nas manobras do Nav2, paradas de segurança e desvios dos obstáculos dinâmicos nos corredores.
- **Incompatibilidade de tópico de velocidade:** o Nav2 publica comandos em `/cmd_vel`, enquanto o controlador diferencial do robô (`diff_cont`) escuta `/diff_cont/cmd_vel_unstamped`, exigindo a ponte implementada no `obstacle_handler`.
- **Inicialização do AMCL e sincronização:** sem a publicação inicial em `/initialpose` e sem o atraso (`nav2_delay`) após o spawn do robô, o Nav2 rejeitava os primeiros objetivos por ausência da transformada `map -> odom`.

---

## 6. O que Pode ser Melhorado (e Como Melhorar)

- **Mapeamento realizado pelo próprio carrinho antes do início do challenge:** implementar uma rotina/etapa inicial de exploração e mapeamento (via `slam_toolbox`) com o próprio robô antes de iniciar a prova, evitando depender exclusivamente de um mapa estático pré-salvo.
- **Ajuste fino de parâmetros do Nav2 (`nav2_params.yaml`):** aumentar limites de velocidade linear/angular e ajustar tolerâncias de chegada (`xy_goal_tolerance`, `yaw_goal_tolerance`) e `inflation_radius` para reduzir o tempo de percurso e melhorar a nota de eficiência temporal.

---

## 7. Contribuições dos Integrantes

| Integrante | Contribuições |
|---|---|
| **GERMANO LUCAS OLIVEIRA RAMALHO** | `Geração do Mapa 2D do Warehouse, Correção de Problemas (EKF e LIDAR) e Testes` |
| **JEFFERSON ALISSON GOMES DE MELO BEZERRA** | `Implementação do Nó de Navegação, Nó de Planejamento e Handler dos Obstáculos` |
| **THIERRY ARAUJO TORQUATO** | `Implementação do Workflow Base, Implementação do EKF e do SLAM no robô e Correção de Problemas (Nó de Navegação e Planejamento)` |
