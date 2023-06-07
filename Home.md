# Actividad 6 (SLAM de LiDAR)

LIDAR (Light Detection and Ranging), es una tecnología que utiliza pulsos de luz láser para medir distancias y crear mapas tridimensionales de objetos y entornos. Funciona enviando ráfagas de luz láser y midiendo el tiempo que tarda en rebotar y regresar al sensor. Con esta información, el LIDAR puede determinar la distancia precisa a un objeto y crear un mapa detallado de su forma y estructura.

**Implementar el código requerido para generar el seguimiento de los siguientes waypoints de forma aleatoria, ajustando los parámetros: sampleTime, tVec, initPose, lidar.scanAngles, lidar.maxRange, waypoints, controller.LookaheadDistance, controller.DesiredLinearVelocity y controller.MaxAngularVelocity. Evadiendo los obstáculos del mapa de navegación “exampleMap”**

Trayectoria 1 

![image](https://github.com/Fridalizett/Actividad-6-SLAM-de-LiDAR/assets/100945720/78aee409-8a20-4669-a62b-f009a28cd334)

``` MATLAB
%% Simulation setup
% Define Vehicle
R = 0.1;                        % Wheel radius [m]
L = 0.5;                        % Wheelbase [m]
dd = DifferentialDrive(R,L);

% Sample time and time array
sampleTime = 0.1;              % Sample time [s]
tVec = 0:sampleTime:22;        % Time array

% Initial conditions
initPose = [4;2;pi/2];            % Initial pose (x y theta)
pose = zeros(3,numel(tVec));   % Pose matrix
pose(:,1) = initPose;

% Load map
close all
load exampleMap

% Create lidar sensor
lidar = LidarSensor;
lidar.sensorOffset = [0,0];
lidar.scanAngles = linspace(-pi/2,pi/2,51);
lidar.maxRange = 5;

% Create visualizer
viz = Visualizer2D;
viz.hasWaypoints = true;
viz.mapName = 'map';
attachLidarSensor(viz,lidar);

%% Path planning and following

% Create waypoints
waypoints = [4 2;
             4 6;
             9 6;
             9 2];

% Pure Pursuit Controller
controller = controllerPurePursuit;
controller.Waypoints = waypoints;
controller.LookaheadDistance = 0.8;
controller.DesiredLinearVelocity = 0.75;
controller.MaxAngularVelocity = 1.5;
```
![image](https://github.com/Fridalizett/Actividad-6-SLAM-de-LiDAR/assets/100945720/7f9fe604-0774-406b-8246-0fa96ffb1dcd)


Trayectoria 2

![image](https://github.com/Fridalizett/Actividad-6-SLAM-de-LiDAR/assets/100945720/4c2b1a8b-51e0-4c43-aa34-0e280087aab5)


``` MATLAB
%% Simulation setup
% Define Vehicle
R = 0.1;                        % Wheel radius [m]
L = 0.5;                        % Wheelbase [m]
dd = DifferentialDrive(R,L);

% Sample time and time array
sampleTime = 0.1;              % Sample time [s]
tVec = 0:sampleTime:27;        % Time array

% Initial conditions
initPose = [2;2;pi/2];            % Initial pose (x y theta)
pose = zeros(3,numel(tVec));   % Pose matrix
pose(:,1) = initPose;

% Load map
close all
load exampleMap

% Create lidar sensor
lidar = LidarSensor;
lidar.sensorOffset = [0,0];
lidar.scanAngles = linspace(-pi/2,pi/2,20);
lidar.maxRange = 5;

% Create visualizer
viz = Visualizer2D;
viz.hasWaypoints = true;
viz.mapName = 'map';
attachLidarSensor(viz,lidar);

%% Path planning and following

% Create waypoints
waypoints = [2 2;
            2 6; 
            4 8; 
            9 8;
            7,6
            9 3;
            7 2];


% Pure Pursuit Controller
controller = controllerPurePursuit;
controller.Waypoints = waypoints;
controller.LookaheadDistance = 0.8;
controller.DesiredLinearVelocity = 0.75;
controller.MaxAngularVelocity = 1.5;

```
![image](https://github.com/Fridalizett/Actividad-6-SLAM-de-LiDAR/assets/100945720/31beff92-92db-4f1f-93d0-05753d55d15d)


Trayectoria 3

![image](https://github.com/Fridalizett/Actividad-6-SLAM-de-LiDAR/assets/100945720/8d467bb5-d767-46cf-b2d1-5adc176da745)


``` MATLAB
%% Simulation setup
% Define Vehicle
R = 0.1;                        % Wheel radius [m]
L = 0.5;                        % Wheelbase [m]
dd = DifferentialDrive(R,L);

% Sample time and time array
sampleTime = 0.1;              % Sample time [s]
tVec = 0:sampleTime:40;        % Time array

% Initial conditions
initPose = [1;1;pi/2];            % Initial pose (x y theta)
pose = zeros(3,numel(tVec));   % Pose matrix
pose(:,1) = initPose;

% Load map
close all
load exampleMap

% Create lidar sensor
lidar = LidarSensor;
lidar.sensorOffset = [0,0];
lidar.scanAngles = linspace(-pi/2,pi/2,20);
lidar.maxRange = 2;

% Create visualizer
viz = Visualizer2D;
viz.hasWaypoints = true;
viz.mapName = 'map';
attachLidarSensor(viz,lidar);

%% Path planning and following

% Create waypoints
waypoints = [1 1;
            2 3;
            2 4;
            1 4;
            1 3;
            1 2; 
            2 2;
            2 1;
            3 1;
            3 2;
            3 3;
            3 4;
            4 4; 
            4 3;
            4 2;
            4 1];




% Pure Pursuit Controller
controller = controllerPurePursuit;
controller.Waypoints = waypoints;
controller.LookaheadDistance = 0.3;
controller.DesiredLinearVelocity = 0.45;
controller.MaxAngularVelocity = 0.9;
```
![image](https://github.com/Fridalizett/Actividad-6-SLAM-de-LiDAR/assets/100945720/b80fec45-8618-4bd7-9998-18387a4be8c6)

**Implementar el código requerido para generar el seguimiento de los siguientes waypoints de forma secuencial: (1, 2), (2, 10), (11, 8), (8, 2), (8, 8) y (1, 2) ajustando los parámetros: sampleTime, tVec, initPose, scanAngles, lidar.maxRange, waypoints,controller.LookaheadDistance, controller.DesiredLinearVelocity y controller.MaxAngularVelocity. Evadiendo los obstáculos del mapa de navegación “exampleMap”**

Trayectoria 4

``` MATLAB
%% Simulation setup
% Define Vehicle
R = 0.1;                        % Wheel radius [m]
L = 0.5;                        % Wheelbase [m]
dd = DifferentialDrive(R,L);

% Sample time and time array
sampleTime = 0.1;              % Sample time [s]
tVec = 0:sampleTime:130;        % Time array

% Initial conditions
initPose = [1;2;pi/2];            % Initial pose (x y theta)
pose = zeros(3,numel(tVec));   % Pose matrix
pose(:,1) = initPose;

% Load map
close all
load exampleMap

% Create lidar sensor
lidar = LidarSensor;
lidar.sensorOffset = [0,0];
lidar.scanAngles = linspace(-pi/2,pi/2,51);
lidar.maxRange = 5;

% Create visualizer
viz = Visualizer2D;
viz.hasWaypoints = true;
viz.mapName = 'map';
attachLidarSensor(viz,lidar);

%% Path planning and following

% Create waypoints
waypoints = [1 2;
            2 10;
            11 8;
            8 2;
            8 8;  
            1 2];




% Pure Pursuit Controller
controller = controllerPurePursuit;
controller.Waypoints = waypoints;
controller.LookaheadDistance = 0.3;
controller.DesiredLinearVelocity = 0.40;
controller.MaxAngularVelocity = 0.9;

```
![image](https://github.com/Fridalizett/Actividad-6-SLAM-de-LiDAR/assets/100945720/f03ab730-352a-4197-913a-5b97ffb42163)

Para alcanzar las trayectorias se modificaron diversos parámetros, para así lograr llegar lo más cercano posible a las coordenadas predefinidas, podemos observar que para algunos puntos es más complicado llegar que para otros, por lo que el ajuste de cada parámetro para cada ruta en particular es muy importante, incluso la trayectoria a seguir se debe escribir pensando en que se pueda llegar de mejor manera a cada punto.

