flowchart TD
    %% Define Custom Color Scheme
    classDef init_style fill:#6c757d,stroke:#495057,stroke-width:2px,color:#fff;
    classDef callback fill:#28a745,stroke:#1e7e34,stroke-width:2px,color:#fff;
    classDef process fill:#007bff,stroke:#0056b3,stroke-width:2px,color:#fff;
    classDef algorithm fill:#17a2b8,stroke:#117a8b,stroke-width:2px,color:#fff;
    classDef decision fill:#ffc107,stroke:#d39e00,stroke-width:2px,color:#000;
    classDef publish fill:#6f42c1,stroke:#543290,stroke-width:2px,color:#fff;
    classDef data fill:#e2e3e5,stroke:#383d41,stroke-width:2px,color:#000;

    %% --- UST SATIR: BASLATMA VE ABONELIK ---
    subgraph TOP [" "]
        direction LR

        %% Node Initialization
        subgraph R1 [Başlatma]
            direction LR
            Start([main\nrclpy.init]) --> Init[__init__ HexapodAutonomousWalker\nParametreler, gait durumu\nyayıncı, abone, 50 Hz timer]
            Init --> Spin[rclpy.spin\nCtrl+C ile kapanır]
        end

        %% --- CMD_VEL PIPELINE ---
        subgraph R2 [cmd_vel aboneliği]
            direction LR
            CmdTopic[/Topic cmd_vel/] --> CmdCB[cmd_vel_callback\nKomutu ve zamanını sakla]
        end

        R1 --> R2
    end

    %% --- TICK PIPELINE ---
    subgraph R3 [tick - her 0.02 s, 50 Hz]
        direction LR
        Tick[tick\nSon komutu oku] --> Timeout{Komut yok veya\n0.3 saniyeden eski mi?}
        Timeout -- Evet --> Zero[cmd = 0, 0, 0\nRobot durur]
        Timeout -- Hayır --> Gait
        Zero --> Gait[[gait_core.gait_step\ndt = 0.02 s]]
        Gait --> PubJoints[/JointTrajectory yayınla\n18 eklem, tek nokta/]
    end

    %% Satırları alt alta bağla
    TOP --> R3
    style TOP fill:none,stroke:none

    %% --- APPLY CLASSES SAFELY ---
    class Start,Init init_style;
    class CmdTopic data;
    class CmdCB callback;
    class Spin,Tick,Zero process;
    class Gait algorithm;
    class Timeout decision;
    class PubJoints publish;
