# Projeto Final de Robotica

## 1. Instalação

Conceda as permições dos scripts para fazer a build da arena e do robô:

```bash
chmod +x build_arena.sh
chmod +x build_robot.sh
```

Execute os scripts:

```bash
./build_arena.sh
./build_robot.sh
```

## 2. Inicialização

Inicializa primeiro a arena, depois o robô.

### Arena

```bash
ros2 launch warehouse_task_challenge arena.launch.py robot_name:=robo-vasco
```

### Robô

```bash
ros2 launch robo-vasco spawn.launch.py
``