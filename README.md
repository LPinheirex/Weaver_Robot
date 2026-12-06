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

## 7. Tópicos ROS

| Tópico | Tipo | Descrição |
|---|---|---|
| `/camera/image_raw` | `sensor_msgs/Image` | Imagem publicada pela câmera |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | Parâmetros de calibração da câmera |
| `/tag_detections` | `apriltag_ros/AprilTagDetectionArray` | Detecções do AprilTag |
| `/tag_pose_string` | `std_msgs/String` | Matriz de transformação publicada para o CoppeliaSim |

## 8. Matriz de transformação

A pose do marcador AprilTag é representada por uma matriz homogênea:

\[
T_{camera}^{tag} =
\begin{bmatrix}
r_{11} & r_{12} & r_{13} & t_x \\
r_{21} & r_{22} & r_{23} & t_y \\
r_{31} & r_{32} & r_{33} & t_z \\
0 & 0 & 0 & 1
\end{bmatrix}
\]

A matriz contém a orientação e a posição do marcador em relação ao referencial da câmera.

A ponte Python converte o quaternion recebido do `apriltag_ros` em uma matriz de rotação e publica o resultado no tópico `/tag_pose_string`. O script Lua recebe a mensagem e apresenta a matriz no console do CoppeliaSim.

## 9. Estado atual e próximas etapas

### Implementado

- Simulação do manipulador UR5 no CoppeliaSim.
- Publicação de imagens da câmera virtual via ROS.
- Publicação das informações de calibração da câmera.
- Detecção do marcador AprilTag pelo `apriltag_ros`.
- Estimativa da pose do marcador em relação à câmera.
- Conversão da pose em matriz de transformação homogênea.
- Comunicação da matriz entre ROS e CoppeliaSim.

### Próximas etapas

- Detecção dos pontos de ancoragem utilizando OpenCV.
- Estimativa das coordenadas métricas dos pontos a partir da referência AprilTag.
- Integração das coordenadas com o algoritmo Weaver.
- Adaptação dos scripts de trajetória no CoppeliaSim.
- Avaliação dos movimentos do UR5 e verificação de colisões.

## 10. Referências

- AprilTag: https://april.eecs.umich.edu/software/apriltag
- ROS Noetic: https://wiki.ros.org/noetic
- CoppeliaSim: https://manual.coppeliarobotics.com
- OpenCV – Hough Circle Transform: https://docs.opencv.org/3.0.0/d4/d70/tutorial_hough_circle.html
