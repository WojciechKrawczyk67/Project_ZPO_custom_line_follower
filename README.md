# Custom Line Follower — ROS 2 Jazzy + Webots + C++17

Autonomiczny robot mobilny o kinematyce **Ackermanna** (tylny napęd + przednia oś skrętna) podążający za czarną linią na wielozakrętowym torze typu **Grand Prix** w symulatorze **Webots**.

Projekt został zaprojektowany w architekturze warstwowo-portowej (*Ports & Adapters* / *Clean Architecture*), która całkowicie oddziela logikę domenową C++17 od middleware ROS 2 oraz silnika symulacyjnego:

- **`src/robot_brain/core/` (`robot_core`)** — niezależna biblioteka statyczna C++17 (bez jakichkolwiek zależności od ROS 2) realizująca:
  - percepcję wizyjną w OpenCV (`OpenCvLineDetector` — wycięcie dolnego ROI, konwersja do skali szarości, progowanie odwrócone `THRESH_BINARY_INV`, odfiltrowanie szumu progiem pola powierzchni `min_area_pixels` oraz wyznaczenie znormalizowanego uchybu bocznego $e \in [-1, 1]$ z momentów geometrycznych obrazu $c_x = m_{10}/m_{00}$),
  - regulację kąta skrętu (`PidController` — dyskretny regulator PID z nasyceniem wyjścia, warunkową blokadą całkowania *anti-windup* oraz zabezpieczeniem przed skokiem pochodnej przy pierwszej próbce i po resecie),
  - logikę nadrzędną i bezpieczeństwo (`LineFollowerBrain` — maszyna stanów `RobotState::STOPPED` / `RobotState::FOLLOWING` z mechanizmem *fail-safe* zatrzymującym napęd i zerującym stan regulatora przy utracie linii, błędnym kroku czasu `dt <= 0` lub wartościach `NaN`/`Inf`),
  - fasadę wytwórczą (`robot_core::createBrain`) składającą kompletny mózg robota na podstawie zagregowanej konfiguracji `SystemConfig`.
- **`src/robot_brain/src/line_follower_node.cpp` (`LineFollowerNode`)** — cienki adapter ROS 2 subskrybujący strumień obrazu z kamery (`SensorDataQoS`), konwertujący klatki przez `cv_bridge` do `cv::Mat`, wywołujący `LineFollowerBrain::step(...)` i publikujący komendy `geometry_msgs/msg/TwistStamped` z kinematycznym przeliczeniem kąta skrętu zwrotnic $\delta$ na prędkość kątową pojazdu:
  $$\omega = \frac{v}{L}\tan(\delta)$$
- **`src/robot_description/`** — parametryczny model URDF/Xacro robota spawnowany bezpośrednio w pamięci symulatora Webots (bez generowania tymczasowych plików `.proto` na dysku), konfiguracja `ros2_control` (`joint_state_broadcaster` + `ackermann_steering_controller`), pliki startowe `launch` oraz trójwymiarowy świat wyścigowy `robot_world.wbt` z teksturą toru `4096×4096 px`.

---

## Status wydań (SemVer)

| Wersja | Etap projektu | Zakres funkcjonalny |
| :--- | :--- | :--- |
| **`v0.1.0`** *(bieżące — 1. wydanie pośrednie)* | Fundament domenowy, symulacja i CI/CD | Biblioteka domenowa `robot_core` (`ILineDetector`, `ISteeringController`, `OpenCvLineDetector`, `PidController`, `LineFollowerBrain`, `createBrain`), pełny zestaw 20 testów jednostkowych GoogleTest/GoogleMock, węzeł ROS 2 `line_follower_node`, model URDF/Xacro z `ackermann_steering_controller`, świat Webots Grand Prix 3D oraz automatyczne pipeline'y GitHub Actions (CI + Release `.tar.gz`). |
| **`v0.2.0`** *(planowane — 2. wydanie pośrednie)* | Rozbudowa algorytmów sterowania i diagnostyki | Dodatkowe warianty algorytmów w hierarchii `ISteeringController` / `ILineDetector` (np. adaptacyjna redukcja prędkości na ostrych łukach, wielopasmowa analiza ROI / predykcja krzywizny), publikacja obrazu diagnostycznego z nałożonym ROI i centroidem oraz telemetrii stanu. |
| **`v1.0.0`** *(planowane — wydanie końcowe)* | Wersja finalna | Strojenie parametrów pod przejazdy wysokiej prędkości, testy integracyjne i walidacyjne pełnych okrążeń, finalna dokumentacja oraz prezentacja działania z paczki wydania. |

---

## Architektura systemu i diagram klas

### Przepływ danych w czasie rzeczywistym

```mermaid
flowchart LR
    subgraph Webots["Symulator Webots"]
        CAM["Kamera pokładowa\n640x480, FOV 72°"]
        JOINTS["Silniki i zwrotnice\nbl/br_wheel, steer_l/r"]
    end

    subgraph ROS2["Warstwa ROS 2 Jazzy"]
        NODE["LineFollowerNode\n(adapter rclcpp::Node)"]
        CTRL["ackermann_steering_controller\n(ros2_control, 50 Hz)"]
    end

    subgraph Core["Biblioteka domenowa robot_core (czysty C++17)"]
        BRAIN["LineFollowerBrain\n(automat FOLLOWING / STOPPED)"]
        DET["OpenCvLineDetector\n(ILineDetector)"]
        PID["PidController\n(ISteeringController)"]
    end

    CAM -- "/camera/image_raw/image_color\nsensor_msgs::Image" --> NODE
    NODE -- "cv::Mat + dt" --> BRAIN
    BRAIN --> DET
    DET -- "LineObservation\n{found, lateral_error}" --> BRAIN
    BRAIN --> PID
    PID -- "steering_angle δ" --> BRAIN
    BRAIN -- "RobotCommand\n{v, δ, state}" --> NODE
    NODE -- "/ackermann_controller/reference\ngeometry_msgs::TwistStamped" --> CTRL
    CTRL --> JOINTS
```

### Diagram klas UML

```mermaid
classDiagram
    direction TB

    namespace robot_core_abstractions {
        class ILineDetector {
            <<interface>>
            +detect(Mat frame) LineObservation*
        }

        class ISteeringController {
            <<interface>>
            +compute(double error, double dt) double*
            +reset() void*
        }
    }

    namespace robot_core_implementations {
        class OpenCvLineDetector {
            -DetectorConfig config_
            +OpenCvLineDetector(DetectorConfig config)
            +detect(Mat frame) LineObservation
        }

        class PidController {
            -PidConfig config_
            -double integral_
            -double prev_error_
            -bool has_prev_error_
            +PidController(PidConfig config)
            +compute(double error, double dt) double
            +reset() void
        }

        class LineFollowerBrain {
            -unique_ptr~ILineDetector~ detector_
            -unique_ptr~ISteeringController~ controller_
            -BrainConfig config_
            -RobotState state_
            +LineFollowerBrain(unique_ptr~ILineDetector~ detector, unique_ptr~ISteeringController~ controller, BrainConfig config)
            +step(Mat frame, double dt) RobotCommand
            +state() RobotState
            +reset() void
        }

        class RobotCore {
            <<factory>>
            +createBrain(SystemConfig config) unique_ptr~LineFollowerBrain~$
        }
    }

    namespace robot_core_types {
        class RobotState {
            <<enumeration>>
            FOLLOWING
            STOPPED
        }

        class LineObservation {
            <<struct>>
            +bool found
            +double lateral_error
        }

        class RobotCommand {
            <<struct>>
            +double linear_velocity
            +double steering_angle
            +RobotState state
        }

        class DetectorConfig {
            <<struct>>
            +int binary_threshold
            +double roi_top_ratio
            +double min_area_pixels
        }

        class PidConfig {
            <<struct>>
            +double kp
            +double ki
            +double kd
            +double min_output
            +double max_output
        }

        class BrainConfig {
            <<struct>>
            +double cruise_speed
            +double max_steering_angle
        }

        class SystemConfig {
            <<struct>>
            +BrainConfig brain
            +DetectorConfig detector
            +PidConfig pid
        }
    }

    namespace robot_core_test_doubles {
        class MockLineDetector {
            <<GoogleMock>>
            +detect(Mat frame) LineObservation
        }

        class MockSteeringController {
            <<GoogleMock>>
            +compute(double error, double dt) double
            +reset() void
        }
    }

    namespace ros2_adapter {
        class rclcpp_Node {
            <<framework>>
        }

        class LineFollowerNode {
            -unique_ptr~LineFollowerBrain~ brain_
            -Subscription~Image~ image_sub_
            -Publisher~TwistStamped~ cmd_pub_
            -double wheelbase_
            -Time last_stamp_
            -bool has_last_stamp_
            +LineFollowerNode()
            -onImage(Image msg) void
        }
    }

    ILineDetector <|.. OpenCvLineDetector : implements
    ILineDetector <|.. MockLineDetector : implements
    ISteeringController <|.. PidController : implements
    ISteeringController <|.. MockSteeringController : implements

    OpenCvLineDetector *-- "1" DetectorConfig : config_
    PidController *-- "1" PidConfig : config_

    LineFollowerBrain *-- "1" ILineDetector : detector_
    LineFollowerBrain *-- "1" ISteeringController : controller_
    LineFollowerBrain *-- "1" BrainConfig : config_
    LineFollowerBrain --> RobotState : state_
    LineFollowerBrain ..> RobotCommand : produces
    ILineDetector ..> LineObservation : produces

    SystemConfig *-- "1" BrainConfig : brain
    SystemConfig *-- "1" DetectorConfig : detector
    SystemConfig *-- "1" PidConfig : pid

    RobotCore ..> SystemConfig : reads
    RobotCore ..> LineFollowerBrain : creates
    RobotCore ..> OpenCvLineDetector : instantiates
    RobotCore ..> PidController : instantiates

    rclcpp_Node <|-- LineFollowerNode : inherits
    LineFollowerNode *-- "1" LineFollowerBrain : brain_
    LineFollowerNode ..> RobotCore : createBrain()
```

---

## Mapa koncepcji obiektowych

Projekt w naturalny i uzasadniony architektonicznie sposób wykorzystuje wszystkie **6 koncepcji programowania obiektowego**:

| Koncepcja | Klasy i pliki | Uzasadnienie zastosowania w projekcie |
| :--- | :--- | :--- |
| **1. Hermetyzacja** | `PidController` ([PidController.hpp](src/robot_brain/core/include/robot_core/PidController.hpp), [PidController.cpp](src/robot_brain/core/src/PidController.cpp))<br>`OpenCvLineDetector` ([OpenCvLineDetector.hpp](src/robot_brain/core/include/robot_core/OpenCvLineDetector.hpp), [OpenCvLineDetector.cpp](src/robot_brain/core/src/OpenCvLineDetector.cpp))<br>`LineFollowerBrain` ([LineFollowerBrain.hpp](src/robot_brain/core/include/robot_core/LineFollowerBrain.hpp), [LineFollowerBrain.cpp](src/robot_brain/core/src/LineFollowerBrain.cpp))<br>`LineFollowerNode` ([line_follower_node.cpp](src/robot_brain/src/line_follower_node.cpp)) | Wewnętrzny stan obiektów (`integral_`, `prev_error_`, `has_prev_error_` w regulatorze PID; `state_`, `config_` w mózgu robota; znaczniki czasu `last_stamp_` w węźle ROS 2) jest ściśle prywatny (`private`). Konstruktory walidują niezmienniki klas przy tworzeniu obiektu (np. nieujemne nastawy PID, `min_output < max_output`, `roi_top_ratio` w przedziale $[0, 1)$, dodatnie `max_steering_angle`), a modyfikacja stanu odbywa się wyłącznie przez kontrolowane metody (`compute()`, `step()`, `reset()`), co uniemożliwia np. ręczne rozsynchronizowanie całki uchybu lub flagi pierwszej próbki pochodnej. |
| **2. Abstrakcja** | `ILineDetector` ([ILineDetector.hpp](src/robot_brain/core/include/robot_core/ILineDetector.hpp))<br>`ISteeringController` ([ISteeringController.hpp](src/robot_brain/core/include/robot_core/ISteeringController.hpp)) | Czysto wirtualne interfejsy definiują minimalne kontrakty domenowe: percepcja dostarcza obserwację `LineObservation detect(const cv::Mat&)`, a regulator wylicza sterowanie `double compute(double error, double dt)` oraz potrafi wyczyścić pamięć `void reset()`. Dzięki temu klasa `LineFollowerBrain` nie zna szczegółów progowania obrazu w OpenCV ani równania różnicowego PID. |
| **3. Dziedziczenie** | `ILineDetector` $\leftarrow$ `OpenCvLineDetector` ([OpenCvLineDetector.hpp](src/robot_brain/core/include/robot_core/OpenCvLineDetector.hpp)), `MockLineDetector` ([test_brain.cpp](src/robot_brain/core/tests/test_brain.cpp))<br>`ISteeringController` $\leftarrow$ `PidController` ([PidController.hpp](src/robot_brain/core/include/robot_core/PidController.hpp)), `MockSteeringController` ([test_brain.cpp](src/robot_brain/core/tests/test_brain.cpp))<br>`rclcpp::Node` $\leftarrow$ `LineFollowerNode` ([line_follower_node.cpp](src/robot_brain/src/line_follower_node.cpp)) | Każdy z interfejsów domenowych stanowi bazę dla hierarchii klas pochodnych obejmującej implementację produkcyjną (`final`) oraz klasę testową GoogleMock (oraz otwiera drogę do dodania kolejnych algorytmów, np. regulatora Pure Pursuit/Stanleya, bez zmian w klasie nadrzędnej). Z kolei w warstwie adaptera `LineFollowerNode` dziedziczy po `rclcpp::Node`, uzyskując dostęp do zegara, parametrów, logowania i komunikacji pub/sub w ROS 2. |
| **4. Polimorfizm** | `LineFollowerBrain` ([LineFollowerBrain.hpp](src/robot_brain/core/include/robot_core/LineFollowerBrain.hpp), [LineFollowerBrain.cpp](src/robot_brain/core/src/LineFollowerBrain.cpp))<br>`createBrain()` ([RobotCore.cpp](src/robot_brain/core/src/RobotCore.cpp))<br>`LineFollowerBrainTest` ([test_brain.cpp](src/robot_brain/core/tests/test_brain.cpp)) | `LineFollowerBrain` przechowuje i wywołuje swoje podsystemy wyłącznie przez polimorficzne uchwyty do typów bazowych (`std::unique_ptr<ILineDetector>` i `std::unique_ptr<ISteeringController>`). W kodzie produkcyjnym fabryka `createBrain()` wstrzykuje do niego `OpenCvLineDetector` i `PidController`, natomiast w testach jednostkowych wstrzykiwane są obiekty `MockLineDetector` i `MockSteeringController`, co pozwala weryfikować logikę automatu stanów i wywołania `reset()` w pełnej izolacji. |
| **5. Kompozycja** | `LineFollowerBrain` ([LineFollowerBrain.hpp](src/robot_brain/core/include/robot_core/LineFollowerBrain.hpp))<br>`SystemConfig` ([RobotCore.hpp](src/robot_brain/core/include/robot_core/RobotCore.hpp))<br>`LineFollowerNode` ([line_follower_node.cpp](src/robot_brain/src/line_follower_node.cpp)) | Zamiast wielokrotnego dziedziczenia zastosowano kompozycję z jednoznacznym właścicielstwem zasobów (`std::unique_ptr`): `LineFollowerBrain` *posiada* detektor, regulator oraz strukturę `BrainConfig`; `LineFollowerNode` *posiada* instancję `LineFollowerBrain`, subskrybenta kamery i publikatora komend; `SystemConfig` składa trzy podkonfiguracje (`BrainConfig`, `DetectorConfig`, `PidConfig`). |
| **6. Obsługa błędów** | `PidController::PidController` ([PidController.cpp](src/robot_brain/core/src/PidController.cpp))<br>`OpenCvLineDetector::OpenCvLineDetector` ([OpenCvLineDetector.cpp](src/robot_brain/core/src/OpenCvLineDetector.cpp))<br>`LineFollowerBrain` ([LineFollowerBrain.cpp](src/robot_brain/core/src/LineFollowerBrain.cpp))<br>`LineFollowerNode` i `main()` ([line_follower_node.cpp](src/robot_brain/src/line_follower_node.cpp)) | Zastosowano dwupoziomową, konsekwentną strategię obsługi błędów:<br>1. **Błędy konfiguracji i kontraktów (czas inicjalizacji):** sygnalizowane rzuceniem wyjątku `std::invalid_argument` (puste wskaźniki `nullptr`, ujemne wzmocnienia, błędne zakresy progów i ROI, `wheelbase <= 0`, wartości `NaN`/`Inf`), przechwytywane w `main()` z bezpiecznym zamknięciem kontekstu `rclcpp::shutdown()`.<br>2. **Błędy czasu rzeczywistego (pętla sterowania):** przechwytywanie `cv_bridge::Exception` przy uszkodzonej ramce obrazu oraz jawny mechanizm *fail-safe* w `step()` i `compute()` — dla pustej klatki, utraty linii, `dt <= 0` lub nieliczbowego sterowania robot natychmiast przechodzi w `RobotState::STOPPED`, zwraca prędkość `0.0` i resetuje regulator zamiast rzucać wyjątek w pętli sterowania. |

---

## Platforma docelowa i wymagania

- **System operacyjny:** Ubuntu 24.04 LTS (`x86_64`)
- **Kompilator i narzędzia C++:** GCC / Clang ze wsparciem **C++17**, `cmake >= 3.16`, `build-essential`
- **Biblioteki warstwy domenowej i testów:** OpenCV 4 (`libopencv-dev`), GoogleTest + GoogleMock (`libgtest-dev`, `libgmock-dev`)
- **Środowisko uruchomieniowe symulacji:**
  - **ROS 2 Jazzy Jalisco** (`rclcpp`, `cv_bridge`, `sensor_msgs`, `geometry_msgs`, `xacro`, `robot_state_publisher`, `controller_manager`, `joint_state_broadcaster`, `ackermann_steering_controller`, `webots_ros2_driver`, `webots_ros2_control`, `webots_ros2_importer`, `rviz2`)
  - **Webots** (R2025a lub nowszy)

Instalacja zależności systemowych na Ubuntu 24.04:

```bash
sudo apt-get update
sudo apt-get install -y \
  build-essential cmake libopencv-dev libgtest-dev libgmock-dev \
  python3-colcon-common-extensions \
  ros-jazzy-cv-bridge ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  ros-jazzy-controller-manager ros-jazzy-joint-state-broadcaster \
  ros-jazzy-ackermann-steering-controller ros-jazzy-webots-ros2-driver \
  ros-jazzy-webots-ros2-control ros-jazzy-webots-ros2-importer ros-jazzy-rviz2
```

---

## Budowanie i uruchamianie testów jednostkowych

Biblioteka domenowa `robot_core` jest całkowicie niezależna od ROS 2 — można ją zbudować i przetestować na czystym Ubuntu 24.04 bez aktywnego środowiska ROS 2.

### Uruchomienie wszystkich testów jednym poleceniem

Z katalogu głównego repozytorium:

```bash
cmake -S src/robot_brain/core -B build_core && cmake --build build_core && ctest --test-dir build_core --output-on-failure
```

Zestaw testów (`test_robot_core` — **20 testów jednostkowych** w GoogleTest / GoogleMock) weryfikuje:
- **`test_pid.cpp` (`PidControllerTest`)** — działanie członów P, I, D, brak skoku pochodnej przy pierwszym kroku (*derivative kick*), nasycenie wyjścia z blokadą *anti-windup*, odporność na `dt <= 0` oraz `NaN`/`Inf`, czyszczenie historii przez `reset()` i odrzucanie błędnych konfiguracji wyjątkiem `std::invalid_argument`.
- **`test_detector.cpp` (`OpenCvLineDetectorTest`)** — walidację `DetectorConfig`, zachowanie dla pustych i białych klatek, odfiltrowywanie drobnego szumu (`< min_area_pixels`), ignorowanie ciemnych obiektów powyżej strefy ROI oraz znak i wartość uchybu dla linii wycentrowanej, przesuniętej w lewo i w prawo (dla obrazów BGR).
- **`test_brain.cpp` (`LineFollowerBrainTest`)** — walidację argumentów konstruktora, współpracę z atrapami `MockLineDetector` i `MockSteeringController`, ograniczanie kąta skrętu do `±max_steering_angle`, przejścia do `RobotState::STOPPED` wraz z wywołaniem `controller->reset()` po utracie linii lub błędnym `dt`, oraz test integracyjny fasady `createBrain()`.

---

## Budowanie i uruchamianie symulacji (ROS 2 + Webots)

### A. Uruchomienie z kodu źródłowego

1. Zbuduj pakiety `robot_brain` i `robot_description` narzędziem `colcon` (z katalogu głównego workspace'u lub repozytorium):

   ```bash
   source /opt/ros/jazzy/setup.bash
   colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
   source install/setup.bash
   ```

2. Uruchom pełną symulację (Webots + spawner URDF + `ros2_control` + `line_follower_node` + podgląd RViz2):

   ```bash
   ros2 launch robot_description robot_webots.launch.py
   ```

3. Alternatywne tryby uruchomienia:

   ```bash
   # Sama symulacja Webots z autonomiczną jazdą po linii (bez okna RViz2)
   ros2 launch robot_description webots_control.launch.py

   # Uruchomienie symulacji bez węzła line_follower_node (np. do ręcznego sterowania)
   ros2 launch robot_description webots_control.launch.py line_follower:=false

   # Podgląd samego modelu URDF/Xacro w RViz2 z suwakami joint_state_publisher_gui
   ros2 launch robot_description display.launch.py
   ```

### B. Uruchomienie bezpośrednio z paczki wydania (`GitHub Releases`)

Każde wydanie oznaczone tagiem `vX.Y.Z` publikuje gotową paczkę `custom_line_follower_vX.Y.Z.tar.gz` na karcie **Releases** w serwisie GitHub. Aby uruchomić program bezpośrednio z pobranej paczki na Ubuntu 24.04 z zainstalowanym ROS 2 Jazzy i Webots:

```bash
tar -xzf custom_line_follower_v0.1.0.tar.gz
cd custom_line_follower_v0.1.0
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
ros2 launch robot_description robot_webots.launch.py
```

### Parametry konfiguracyjne węzła `line_follower_node`

| Parametr ROS 2 | Domyślna wartość | Opis |
| :--- | :---: | :--- |
| `camera_topic` | `"/camera/image_raw/image_color"` | Topik wejściowy obrazu z kamery (`sensor_msgs/msg/Image`) |
| `cmd_vel_topic` | `"/ackermann_controller/reference"` | Topik wyjściowy sterowania (`geometry_msgs/msg/TwistStamped`) |
| `wheelbase` | `0.36` | Rozstaw osi robota $L$ [m] (musi być $> 0$) |
| `cruise_speed` | `0.4` | Prędkość przelotowa $v$ w stanie `FOLLOWING` [m/s] |
| `max_steering_angle` | `0.6` | Maksymalny kąt skrętu kół przednich $\delta_{\max}$ [rad] |
| `kp` / `ki` / `kd` | `0.8` / `0.0` / `0.1` | Wzmocnienia członów P, I, D regulatora skrętu |
| `binary_threshold` | `80` | Próg jasności `[0..255]` dla `cv::THRESH_BINARY_INV` |
| `roi_top_ratio` | `0.6` | Górna granica ROI jako ułamek wysokości obrazu (analizowane dolne 40%) |
| `min_area_pixels` | `100.0` | Minimalna liczba pikseli maski wymagana do uznania linii za widoczną |

---

## Struktura repozytorium

```text
.
├── .github/workflows/
│   ├── ci.yml                         # Pipeline CI: budowanie CMake + testy jednostkowe CTest przy pushu do main
│   └── release.yml                    # Pipeline CD: testy + colcon build w kontenerze ROS 2 Jazzy + publikacja .tar.gz dla tagów vX.Y.Z
├── src/
│   ├── robot_brain/
│   │   ├── core/                      # Czysta warstwa domenowa C++17 (biblioteka statyczna robot_core)
│   │   │   ├── include/robot_core/    # Interfejsy ILineDetector, ISteeringController, klasy i struktury konfiguracyjne
│   │   │   ├── src/                   # Implementacje PidController, OpenCvLineDetector, LineFollowerBrain, RobotCore
│   │   │   └── tests/                 # Testy jednostkowe GoogleTest / GoogleMock (test_pid, test_detector, test_brain)
│   │   └── src/
│   │       └── line_follower_node.cpp # Węzeł-adapter ROS 2 (LineFollowerNode)
│   └── robot_description/
│       ├── config/controllers.yaml    # Konfiguracja controller_manager i ackermann_steering_controller
│       ├── launch/                    # Pliki startowe (webots_control, robot_webots, display)
│       ├── meshes/                    # Siatki geometryczne STL podwozia, kół, zwrotnic i kamery
│       ├── rviz/robot.rviz            # Konfiguracja wizualizacji RViz2
│       ├── urdf/                      # Parametryczny opis robota Xacro i interfejsów ros2_control
│       └── worlds/                    # Świat Webots Grand Prix 3D (robot_world.wbt) i tekstura toru (textures/track.png)
└── README.md
```

---

## Pipeline CI/CD

Automatyzacja procesu budowania, testowania i wydawania znajduje się w katalogu [`.github/workflows/`](.github/workflows):

1. **Pipeline testowy — [`ci.yml`](.github/workflows/ci.yml)**
   - Uruchamiany automatycznie przy każdym `push` oraz `pull_request` do gałęzi `main`.
   - Na maszynie `ubuntu-24.04` instaluje zależności C++ (`cmake`, `libopencv-dev`, `libgtest-dev`, `libgmock-dev`), kompiluje bibliotekę `robot_core` wraz z binarką `test_robot_core` i wykonuje wszystkie testy przez `ctest --output-on-failure`.
2. **Pipeline wydania — [`release.yml`](.github/workflows/release.yml)**
   - Uruchamiany **wyłącznie** dla commitów oznaczonych tagiem w formacie wersjonowania semantycznego `vX.Y.Z` (`v[0-9]+.[0-9]+.[0-9]+`, np. `v0.1.0`, `v0.2.0`, `v1.0.0`).
   - W oficjalnym kontenerze `ros:jazzy-ros-base` najpierw buduje i weryfikuje testy jednostkowe `robot_core` w trybie `Release`, następnie kompiluje pełne pakiety ROS 2 (`colcon build`), pakuje katalog `install/` wraz z `README.md` do archiwum `custom_line_follower_vX.Y.Z.tar.gz` i automatycznie publikuje wydanie w **GitHub Releases** (`softprops/action-gh-release@v2`).

Tworzenie nowego wydania:

```bash
git tag v0.1.0
git push origin v0.1.0
```

---

## Rejestr użycia LLM

Zgodnie z wymaganiami projektowymi poniżej zestawiono wszystkie obszary projektu, w których korzystano ze wsparcia modeli językowych, wraz z określeniem charakteru użycia oraz sposobu weryfikacji:

| Plik / fragment | Narzędzie | Do czego użyto i jak zweryfikowano |
| :--- | :--- | :--- |
| Cały projekt (koncepcja i architektura) | Gemini | **Wyłącznie doradztwo (bez generowania kodu):** konsultacja ogólnej koncepcji projektu, podziału na moduły w architekturze *Ports & Adapters* (wydzielenie biblioteki domenowej `robot_core`, interfejsów `ILineDetector` i `ISteeringController` oraz fasady `createBrain`) oraz założeń technicznych przed implementacją. |
| `src/robot_brain/core/include/robot_core/*.hpp`, `src/robot_brain/core/src/*.cpp`, `src/robot_brain/src/line_follower_node.cpp` | Gemini | **Wyłącznie doradztwo (kod napisany samodzielnie przez autora):** konsultacja zakresu odpowiedzialności poszczególnych klas na zasadzie wejście–wyjście (jakie dane klasa ma przyjmować i jaki wynik zwracać). Całą implementację napisano ręcznie, a poprawność zweryfikowano kompilacją z flagami `-Wall -Wextra -Wpedantic`, 20 testami jednostkowymi oraz testem w pętli zamkniętej w symulatorze Webots. |
| `src/robot_brain/core/tests/test_pid.cpp`, `test_detector.cpp`, `test_brain.cpp` | Gemini | **Wyłącznie doradztwo w zakresie doboru przypadków testowych:** konsultacja tego, jakie zachowania i przypadki brzegowe warto sprawdzić w poszczególnych klasach (`NaN`/`Inf`, szum poniżej `min_area_pixels`, obiekty powyżej ROI, izolacja `LineFollowerBrain` przy użyciu GoogleMock). Zweryfikowano przez `ctest --output-on-failure` (20/20 testów przechodzi) oraz sprawdzenie czułości asercji. |
| `src/robot_brain/CMakeLists.txt`, `src/robot_brain/core/CMakeLists.txt`, `src/robot_description/CMakeLists.txt` | Gemini | **Wygenerowanie konfiguracji budowania ze zmianami autora:** przygotowanie konfiguracji CMake dla niezależnej biblioteki `robot_core` (OpenCV, GoogleTest/GoogleMock) oraz pakietów ROS 2 `robot_brain` i `robot_description`. Zweryfikowano budowaniem standalone (`cmake`) oraz w workspace ROS 2 (`colcon build`). |
| `src/robot_description/launch/*.launch.py` | Gemini (Antigravity) | **Kod wygenerowany i zweryfikowany w symulacji:** refaktoryzacja i uproszczenie plików `webots_control.launch.py`, `robot_webots.launch.py` i `display.launch.py` — spawnowanie modelu w pamięci przez `Ros2Supervisor` + `URDFSpawner` oraz automatyczny start `line_follower_node` po aktywacji kontrolerów. Zweryfikowano uruchomieniem pełnej symulacji i inspekcją logów procesów. |
| `src/robot_description/worlds/robot_world.wbt` | Gemini (Antigravity) | **Kod wygenerowany i zweryfikowany w symulacji:** wygenerowanie pliku świata 3D VRML (konfiguracja podłoża, oświetlenia oraz obiektów scenografii toru). Zweryfikowano uruchomieniem symulacji i przejazdem robota w Webots. |
| `.gitignore`, `.github/workflows/ci.yml`, `.github/workflows/release.yml` | Gemini | **Konsultacja i wygenerowanie konfiguracji ze zmianami autora:** wygenerowano reguły `.gitignore` dla ROS 2/CMake/Webots oraz konfigurację workflowów GitHub Actions (budowanie i testy `robot_core` oraz paczkowanie artefaktu `.tar.gz` w kontenerze `ros:jazzy-ros-base` dla tagów `vX.Y.Z`). Zweryfikowano lokalnym wykonaniem komend CMake/Colcon oraz uruchomieniem akcji na GitHubie. |
| `README.md` | Gemini (Antigravity) | **Wygenerowano dokumentację i diagramy Mermaid na podstawie kodu źródłowego:** opracowanie opisu architektury, diagramów `flowchart` i `classDiagram`, mapy koncepcji OOP, instrukcji budowania/wydań oraz rejestru LLM, zweryfikowane z rzeczywistymi nagłówkami C++, plikami CMake i konfiguracją CI/CD. |


