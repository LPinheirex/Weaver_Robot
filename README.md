# Weaver_Robot

## 1. Sobre o projeto

Este projeto desenvolve um sistema de localização de pontos de ancoragem por visão monocular, integrado a um manipulador robótico UR5. O sistema utiliza a localização dos pontos para gerar e executar trajetórias de tecelagem (*weaving*).

A aplicação é desenvolvida em **CoppeliaSim 4.10.0**, **ROS Noetic** e **OpenCV**. Um marcador **AprilTag** estabelece a referência espacial; os pontos de ancoragem são detectados na imagem e convertidos para coordenadas métricas para serem utilizados pelo algoritmo Weaver.

## 2. Arquitetura do sistema

O fluxo de processamento é dividido em quatro etapas:

1. **CoppeliaSim:** simula o UR5, a câmera e o ambiente de trabalho. Publica a imagem da câmera e as informações de calibração via ROS.
2. **Localização AprilTag:** o pacote `apriltag_ros` detecta o marcador e estima sua pose em relação à câmera. O nó `tag_bridge.py` converte essa pose em uma matriz de transformação homogênea 4×4 e a disponibiliza ao CoppeliaSim pelo tópico `/tag_pose_string`.
3. **Detecção e localização dos pontos:** o nó `hough_circle_detector.py` processa a imagem com OpenCV e detecta os centros das cabeças circulares dos pinos por meio da Transformada de Hough para círculos. O nó `pin_coordinate_transform.py` utiliza os centros em pixels, os parâmetros intrínsecos da câmera e a pose da AprilTag para calcular as coordenadas métricas dos pontos.
4. **Planejamento e execução:** os scripts Lua no CoppeliaSim transformam as coordenadas para o referencial da base do UR5, recebem a sequência do algoritmo Weaver, calculam os pontos da trajetória e comandam o manipulador.

## 3. Detecção e transformação dos pontos

### 3.1 Detecção por Hough Circle

O detector recebe a imagem da câmera, aplica o recorte da região de interesse e o processamento de imagem configurado no código. Em seguida, utiliza `cv2.HoughCircles()` para localizar os contornos circulares correspondentes às cabeças dos pinos.

Os centros detectados são publicados em pixels. O detector também publica imagens de visualização e utiliza uma solicitação com a quantidade esperada de pontos para verificar se a detecção foi concluída.

### 3.2 Conversão para coordenadas métricas

O nó `pin_coordinate_transform.py` utiliza:

- a matriz intrínseca da câmera, recebida em `/camera/camera_info`;
- a pose da AprilTag, recebida em `/tag_pose_string`;
- os centros dos pinos em pixels, recebidos em `/hough_circles/centers`.

Para cada centro em pixels, o nó constrói um raio no referencial da câmera usando a matriz intrínseca inversa. Esse raio é interceptado com o plano definido a partir da pose da AprilTag. As coordenadas resultantes são publicadas em `/pins/camera_coordinates`, acompanhadas dos identificadores dos pontos.

**Parâmetro geométrico importante:** o deslocamento padrão entre o plano da AprilTag e o plano dos pinos é de **10 mm** (`pin_plane_offset = 0.010 m`). Esse valor deve corresponder à geometria real da montagem. O método pressupõe que os planos sejam paralelos ou que a diferença entre eles seja conhecida.

## 4. Planejamento da trajetória Weaver

Os scripts de cinemática no CoppeliaSim recebem as coordenadas dos pinos e as convertem do referencial da câmera para o referencial da base do UR5. A sequência Weaver determina a ordem em que os pontos serão contornados.

Para cada pino da sequência, o cálculo da trajetória gera três pontos principais:

- **Q1:** aproximação entre o pino anterior e o pino atual, com velocidade orientada para fora em relação ao centro de referência;
- **Q2:** ponto de contorno próximo ao pino atual, com deslocamento de referência e velocidade tangencial;
- **Q3:** saída entre o pino atual e o próximo, com velocidade orientada para dentro em relação ao centro de referência.

A orientação do TCP é recalculada com base na pose capturada da AprilTag. A trajetória é então convertida em comandos para as juntas do UR5 por meio da cinemática inversa.

## 5. Requisitos

- Ubuntu 20.04 64 bits;
- ROS Noetic;
- CoppeliaSim 4.10.0;
- interface/plugin ROS do CoppeliaSim (`simROS` ou configuração equivalente utilizada pela cena);
- Python 3;
- `apriltag_ros`;
- OpenCV e `cv_bridge`;
- bibliotecas Python utilizadas pelos nós, incluindo `rospy` e `numpy`.

Instalação dos pacotes ROS principais:

```bash
sudo apt update
sudo apt install ros-noetic-apriltag-ros ros-noetic-cv-bridge ros-noetic-image-view
```

## 6. Instalação e compilação

Clone o repositório:

```bash
git clone https://github.com/SEU_USUARIO/Weaver_Robot.git
cd Weaver_Robot/weaver_ws
```

Configure o ambiente e compile o workspace:

```bash
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash
```

Para que os nós Python possam ser executados com `rosrun`, verifique se os arquivos estão na pasta `scripts/`, possuem permissão de execução e estão instalados/configurados no `CMakeLists.txt` conforme necessário.

## 7. Configurações importantes

### AprilTag

A configuração do `apriltag_ros` deve utilizar a família de marcadores correspondente ao marcador físico (no projeto, `tag36h11`). O parâmetro `tag_size` deve ser igual ao comprimento real da aresta do marcador impresso, em metros. O arquivo YAML de configuração pode estar na instalação do ROS, fora deste repositório.

### Plano dos pinos

O parâmetro `pin_plane_offset` do nó `pin_coordinate_transform.py` define a distância entre o plano de referência da AprilTag e o plano dos pinos. O valor padrão utilizado no código é `0.010` m.

### Quantidade de pinos

A quantidade esperada é solicitada pelo fluxo de detecção. O detector só deve sinalizar conclusão válida quando localizar a quantidade requisitada; a transformação também verifica a quantidade recebida antes de publicar as coordenadas.

## 8. Execução

A execução requer o ROS Master, a simulação do CoppeliaSim e os nós ROS do sistema.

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

Abra a cena `coppeliasim/UR5vv10.ttt` e inicie a simulação.

**Terminal 3 – Sistema AprilTag e ponte ROS-CoppeliaSim**

```bash
source /opt/ros/noetic/setup.bash
source ~/Weaver_Robot/weaver_ws/devel/setup.bash
roslaunch apriltag_coppelia_bridge april_tag_system.launch
```

A sequência de execução do Weaver e os comandos de movimentação são acionados pela interface/scripts da cena do CoppeliaSim.

## 9. Tópicos ROS

| Tópico | Tipo | Descrição |
|---|---|---|
| `/camera/image_raw` | `sensor_msgs/Image` | Imagem publicada pela câmera virtual. |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | Parâmetros intrínsecos da câmera. |
| `/tag_detections` | `apriltag_ros/AprilTagDetectionArray` | Detecções e poses dos marcadores AprilTag. |
| `/tag_pose_string` | `std_msgs/String` | Matriz homogênea da pose da AprilTag serializada como texto. |
| `/hough_circles/request` | `std_msgs/Int32` | Solicitação da quantidade esperada de pinos. |
| `/hough_circles/centers` | `sensor_msgs/PointCloud` | Centros dos pinos detectados na imagem. |
| `/hough_circles/done` | `std_msgs/Int32` | Estado/conclusão da etapa de detecção. |
| `/hough_circles/image` | `sensor_msgs/Image` | Imagem de visualização do detector. |
| `/hough_circles/processed_image` | `sensor_msgs/Image` | Imagem processada pelo detector. |
| `/pins/camera_coordinates` | `sensor_msgs/PointCloud` | Coordenadas métricas dos pinos no referencial da câmera, com identificadores. |

Os tópicos listados correspondem às interfaces utilizadas pelos nós. Os nomes efetivamente ativos podem depender dos parâmetros e remapeamentos definidos no arquivo launch.

## 10. Sinais de integração no CoppeliaSim

Além dos tópicos ROS, os scripts Lua utilizam sinais internos do CoppeliaSim para trocar dados e controlar as etapas. Entre eles estão:

- `tagPoseMatrix`: matriz da pose da AprilTag;
- `tagPoseReady` e `tagDetected`: estado da captura/detecção da AprilTag;
- `tagCaptureRequest` e `tagSearchEnabled`: solicitação e habilitação da busca da AprilTag;
- `pinCoordinatesCamera`, `pinCoordinatesCount` e `pinCoordinatesReady`: dados dos pinos recebidos do ROS;
- `pinDetectionRequest` e `pinDetectionDone`: solicitação e estado da detecção dos pinos.

## 11. Referências

- AprilTag: https://april.eecs.umich.edu/software/apriltag
- ROS Noetic: https://wiki.ros.org/noetic
- CoppeliaSim: https://manual.coppeliarobotics.com
- OpenCV – Hough Circle Transform: https://docs.opencv.org/3.0.0/d4/d70/tutorial_hough_circle.html
