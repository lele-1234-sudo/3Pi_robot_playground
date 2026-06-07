#ifndef _LINESENSORS_H
#define _LINESENSORS_H
#define NUM_SENSORS 5
const int sensor_pins[ NUM_SENSORS ] = { A11, A0, A2, A3, A4 };
#define EMIT_PIN   11

class LineSensors_c {
  public:
  
    float readings[ NUM_SENSORS ];
    float minimum[ NUM_SENSORS ];
    float maximum[ NUM_SENSORS ];
    float scaling[ NUM_SENSORS ];
    float calibrated[ NUM_SENSORS ];
    
    LineSensors_c() {
      // leave this empty
    }

    void initialiseForADC() {
      pinMode( EMIT_PIN, OUTPUT );
      digitalWrite( EMIT_PIN, HIGH );

      // Configure the line sensor pins
      for( int sensor = 0; sensor < NUM_SENSORS; sensor++ ) {
        pinMode( sensor_pins[sensor], INPUT_PULLUP );
      }
    } // 初始化结束



    void readSensorsADC() {
      initialiseForADC();
      for( int sensor = 0; sensor < NUM_SENSORS; sensor++ ) {
        readings[sensor] = analogRead(sensor_pins[sensor]);
      }
    } // End of readSensorsADC()

    void calcCalibratedADC() {
      readSensorsADC();
      for( int sensor = 0; sensor < NUM_SENSORS; sensor++ ) {
        float range = maximum[sensor] - minimum[sensor];
        if (range <= 0.0f) {
          calibrated[sensor] = 0.0f;
        } else {
          calibrated[sensor] = 1.0 - ((readings[sensor] - minimum[sensor]) / range);
          if (calibrated[sensor] < 0.0f) calibrated[sensor] = 0.0f;
          if (calibrated[sensor] > 1.0f) calibrated[sensor] = 1.0f;
        }
      }
    } // End of calcCalibratedADC()



    void initialiseForDigital() {
      
      // Ensure that the IR LEDs are on
      // for line sensing
      pinMode( EMIT_PIN, OUTPUT );
      digitalWrite( EMIT_PIN, HIGH );
    } 
    
    void readSensorsDigital() {
      for (int sensor = 0; sensor < NUM_SENSORS; sensor++) {
        calibrated[sensor] = digitalRead(sensor_pins[sensor]);
      }
    }
    
    bool isOnLine(int which_sensor, float threshold = 0.6f) {
      if (which_sensor < 0 || which_sensor >= NUM_SENSORS) return false;
      // 使用 calibrated 数值判断
      return (calibrated[which_sensor] > threshold);
    }
    
    bool isAnyOnLine(float threshold = 0.6f) {
      for (int i = 0; i < NUM_SENSORS; i++) {
        if (calibrated[i] > threshold) return true;
      }
      return false;
    }    

}; // End of LineSensor_c class defintion



#endif
