# Weaver_Robot

## 1. Sobre o projeto

Projeto de pesquisa de mestrado que tem como objetivo desenvolver um sistema de localização de pontos de ancoragem por visão monocular, integrado a um manipulador robótico UR5, para aplicação em trajetórias de tecelagem (*weaving*).

O sistema utiliza uma câmera integrada ao CoppeliaSim, ROS Noetic e marcadores AprilTag para estabelecer uma referência espacial.

## 2. Arquitetura do sistema

O sistema está organizado em três partes:

1. **CoppeliaSim:** simulação do manipulador UR5, câmera e ambiente de trabalho. Publica imagens e informações de calibração da câmera via ROS.
2. **ROS Noetic e AprilTag:** processa as imagens, detecta o marcador AprilTag e estima sua pose em relação à câmera.
3. **Ponte ROS-CoppeliaSim:** converte a pose detectada em uma matriz de transformação homogênea 4×4 e publica o resultado para o CoppeliaSim.

Nas próximas etapas, será implementada a detecção dos pontos de ancoragem por processamento de imagens.

O algoritmo Weaver é responsável por definir a sequência de pontos a serem contornados. O cálculo das trajetórias e a execução dos movimentos do UR5 são realizados por scripts no CoppeliaSim.

## 3. Estrutura do repositório

```text
Weaver_Robot/
├── README.md
├── .gitignore
├── weaver_ws/
│   └── src/
│       └── apriltag_coppelia_bridge/
│           ├── CMakeLists.txt
│           ├── package.xml
│           ├── launch/
│           │   └── april_tag_system.launch
│           └── scripts/
│               └── tag_bridge.py
└── coppeliasim/
    └── UR5v6.ttt
```

## 4. Requisitos

- Ubuntu 20.04 64 bits
- ROS Noetic
- CoppeliaSim 4.x
- Plugin simROS para CoppeliaSim
- Python 3
- Pacote `apriltag_ros`

Instalação do pacote AprilTag:

```bash
sudo apt update
sudo apt install ros-noetic-apriltag-ros
```

## 5. Instalação

Clone o repositório:

```bash
git clone https://github.com/SEU_USUARIO/Weaver_Robot.git
```

Entre no workspace e compile:

```bash
cd Weaver_Robot/weaver_ws
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash
```

## 6. Execução

A execução utiliza três terminais.

**Terminal 1 – ROS Master**

```bash
source /opt/ros/noetic/setup.bash
roscore
```

**Terminal 2 – CoppeliaSim**

```bash
source /opt/ros/noetic/setup.bash
cd /opt/coppeliasim
LC_NUMERIC=en_US.UTF-8 ./coppeliaSim.sh
```

Abra a cena `coppeliasim/UR5v6.ttt` e inicie a simulação.

**Terminal 3 – Sistema AprilTag**

```bash
source /opt/ros/noetic/setup.bash
source ~/Weaver_Robot/weaver_ws/devel/setup.bash
roslaunch apriltag_coppelia_bridge april_tag_system.launch
```
