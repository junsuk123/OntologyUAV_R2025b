# Unreal Engine 연동 가이드 (MATLAB R2025b)

## 중요한 구분

- `run_demo.m`: MATLAB 자체 6-DOF 동역학, 기하학적 장애물, 통계적 센서 모델로 실행하는 기본 시뮬레이터.
- `run_uav_toolbox_scene.m`: UAV Toolbox의 `uavScenario` cuboid/mesh 장면으로 궤적을 재생하고 GPS/LiDAR 모델을 연결하는 MATLAB 시나리오.
- Unreal Engine photorealistic sensor simulation: Simulink + UAV Toolbox + Simulink 3D Animation이 필요한 별도 co-simulation 경로.

MathWorks의 UAV Toolbox 문서에 따르면 Unreal Engine 시뮬레이션은 Simulink 환경에서 실행되며 Simulink 3D Animation이 필요합니다. 카메라·LiDAR 센서 데이터는 장면의 실제 기하 및 렌더링을 기반으로 생성할 수 있습니다.

## R2025b 권장 구성

1. MATLAB R2025b에 UAV Toolbox, Simulink, Simulink 3D Animation을 설치합니다.
2. MATLAB Help Center에서 다음 공식 예제를 엽니다.
   - UAV Package Delivery
   - Simulate Safe Landing of UAV in Unexplored Environment Using Unreal Engine
   - Simulate UAV Scenario Trajectory in Unreal Engine Environment
3. Unreal scene은 US City Block 또는 Suburban을 사용합니다.
4. `Simulation 3D Scene Configuration`으로 장면을 설정합니다.
5. `Simulation 3D UAV Vehicle` 블록으로 UAV actor를 구성합니다.
6. `Simulation 3D Camera` 및 `Simulation 3D Lidar` 블록을 UAV에 장착합니다.
7. 본 프로젝트의 상위 제어기 출력 `[ax, ay, az, yawRate]`를 Simulink의 guidance/position controller 입력으로 연결합니다.
8. Simulink plant의 실제 상태를 본 프로젝트의 sensor/estimator/router 입력으로 연결합니다.
9. 센서 데이터는 Unreal camera/LiDAR output을 사용하고, IMU/GNSS는 UAV Toolbox 또는 Navigation/Sensor Fusion Toolbox의 통계적 센서 모델과 함께 사용합니다.

## 권장 블록 구조

```text
Simulation 3D Scene Configuration
        |
Simulation 3D UAV Vehicle
        |
   +----+---------------------+
   |                          |
Simulation 3D Camera     Simulation 3D Lidar
   |                          |
Image / Depth / Semantic  Point Cloud
   |                          |
   +-----------+--------------+
               |
      Perception / State Estimator
               |
      Ontology + R-GAT Router
               |
      Skill Policy (PPO/SAC/TD3)
               |
      Position / Attitude Controller
               |
         6-DOF UAV Plant
               |
        UAV Vehicle Actor
```

## photorealistic simulation을 별도 경로로 두는 이유

`uavScenario`는 MATLAB에서 빠르게 장면을 구성하고 알고리즘을 검증하기에 적합합니다. 반면 Unreal co-simulation은 Simulink 3D Animation의 Scene Configuration 및 센서 블록과 결합해야 하므로, 기본 MATLAB 연구 코드와 분리하는 편이 재현성과 디버깅 측면에서 유리합니다.

## 실제 센서 사양 반영

실제 기체의 센서 데이터시트 또는 Allan variance 시험 결과를 확보한 뒤 다음을 조정합니다.

- IMU: noise density, bias instability, random walk, range, resolution, sample rate
- GNSS: horizontal/vertical accuracy, update rate, multipath, outage, antenna placement
- Camera: intrinsics, distortion, exposure, frame rate, rolling/global shutter, FOV
- LiDAR: scan pattern, beam divergence, angular resolution, range noise, reflectivity, return mode
- Barometer: noise, drift, temperature sensitivity
- Magnetometer: hard/soft iron bias, magnetic disturbance
- Wind: steady wind, gust, turbulence spectrum

기본 MATLAB 모델은 연구용 stochastic model이며, 데이터시트/실측 보정 없이 실제 센서와 동일한 성능을 보장하지 않습니다.
