#pragma once
    class Constants {
        public:

        class kController {
            public:
                static constexpr int CONTROLLER_PORT = 1;

                static constexpr double DEAD_ZONE = 10.0;
                static constexpr double TURN_DEAD_ZONE = 5.0;

                static constexpr double MAX_SPEED = 127.0; 

                static constexpr double TURN_SENSATIVITY = 1;
        };

        class kDrive {
            public:
                static constexpr int FR_PORT = 1; //8
                static constexpr int FL_PORT = 2; //20
                static constexpr int BL_PORT = 3; //14
                static constexpr int BR_PORT = 4; //7
                static constexpr int TL_PORT = 5; //15
                static constexpr int TR_PORT = 6; //5

                static constexpr double DRIVE_WIDTH = 12.0;
                static constexpr double DRIVE_LENGTH = 12.0;
                static constexpr double WHEEL_DIAMETER = 4.0; // inches
                static constexpr double WHEEL_CIRCUMFERENCE = WHEEL_DIAMETER * 3.14159265359;
                static constexpr double WHEEL_BASE = 10.0; // inches
        };

        class kIntake {
            public:
                static constexpr int INTAKE_PORT = 7;
        };

        class kSensors {
            public:
                static constexpr int COLOR_PORT = 8;
                static constexpr int DISTANCE_PORT = 9;
                static constexpr int IMU_PORT = 10;
                static constexpr int GPS_PORT = 11;
        };

        class kPathFinder {
            public:
                static constexpr double DEFAULT_MAX_SPEED = 50.0; // units per second
                static constexpr double DEFAULT_ACCELERATION = 20.0; // units per second^2
                static constexpr double DEFAULT_TOLERANCE = 1.0; // units
        };

    };