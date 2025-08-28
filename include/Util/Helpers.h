#ifndef INCLUDE 
#define INCLUDE

  #include <vector>
  #include <string>
/* device specific */

  const float autonomous_rotation_scaler = 0.4; ///

  /* math constants */

  const float PI = 3.14159265359;
  const float E = 2.71828182846;
  const float SMALL = 0.00001;

  /* conversions */

  const float RadToDeg = 180 / PI;  /// multiply to convert from radian to degree, divide to convert from degree to radian

  /* miscellaneous */

  const int band = 5;
  const int string_offset = 5; // pixels
  const int fieldLength = 142; // inches

  /* enums */

  enum ElementType {button, selectableButton, image, info, graph};

  /* structs */

  struct Doublet {
    float num1;
    float num2;
  };

  struct Triplet {
    float num1; 
    float num2;
    float num3;
  };

  struct Quadruplet {
    float num1;
    float num2;
    float num3;
    float num4;
  };
#endif