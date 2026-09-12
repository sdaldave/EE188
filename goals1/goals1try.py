#   motordemo.py

import pigpio
import sys
import time
import traceback

PIN_MOTOR1_LEGA = 8  # Left Motor Forward
PIN_MOTOR1_LEGB = 7  # Left Motor Backward
PIN_MOTOR2_LEGA = 6  # Right Motor Forward 
PIN_MOTOR2_LEGB = 5  # Right Motor Backward 

if __name__ == "__main__":
    print("Setting up the GPIO...")
    io = pigpio.pi()
    if not io.connected:
        print("Unable to connect to pigpio daemon!")
        sys.exit(0)
    
    io.set_mode(PIN_MOTOR1_LEGA, pigpio.OUTPUT)
    io.set_mode(PIN_MOTOR1_LEGB, pigpio.OUTPUT)
    io.set_mode(PIN_MOTOR2_LEGA, pigpio.OUTPUT)
    io.set_mode(PIN_MOTOR2_LEGB, pigpio.OUTPUT)

    io.set_PWM_range(PIN_MOTOR1_LEGA, 255)
    io.set_PWM_range(PIN_MOTOR1_LEGB, 255)
    io.set_PWM_range(PIN_MOTOR2_LEGA, 255)
    io.set_PWM_range(PIN_MOTOR2_LEGB, 255)
    
    io.set_PWM_frequency(PIN_MOTOR1_LEGA, 1000)
    io.set_PWM_frequency(PIN_MOTOR1_LEGB, 1000)
    io.set_PWM_frequency(PIN_MOTOR2_LEGA, 1000)
    io.set_PWM_frequency(PIN_MOTOR2_LEGB, 1000)

    io.set_PWM_dutycycle(PIN_MOTOR1_LEGA, 0)
    io.set_PWM_dutycycle(PIN_MOTOR1_LEGB, 0)
    io.set_PWM_dutycycle(PIN_MOTOR2_LEGA, 0)
    io.set_PWM_dutycycle(PIN_MOTOR2_LEGB, 0)

    try:
        print("Code running. Waiting 2 seconds before moving...")
        time.sleep(2) # 2-second delay for to initialize
        
        # --- STRAIGHT LINE TUNING ---
        LEFT_SPEED = 255      # Lower if drifting RIGHT
        RIGHT_SPEED = 255     # Lower if drifting LEFT
	# wheels are not yet stable thus tried adjusting speed of wheel
        
        TURN_SPEED = 255      
        STRAIGHT_TIME = 1.5  # not fixed to 1 meter; limited space 
        TURN_TIME = 1       
        
        for step in range(4):
            print(f"--- Side {step + 1} ---")
            
            # 1. Move Forward
            print("Forward")
            io.set_PWM_dutycycle(PIN_MOTOR1_LEGA, LEFT_SPEED)
            io.set_PWM_dutycycle(PIN_MOTOR1_LEGB, 0)
            io.set_PWM_dutycycle(PIN_MOTOR2_LEGA, RIGHT_SPEED)
            io.set_PWM_dutycycle(PIN_MOTOR2_LEGB, 0)
            time.sleep(STRAIGHT_TIME)
            
            # 2. Stop briefly
            print("Stop")
            io.set_PWM_dutycycle(PIN_MOTOR1_LEGA, 0)
            io.set_PWM_dutycycle(PIN_MOTOR2_LEGA, 0)
            time.sleep(0.5)
            
            # 3. Turn 90 Degrees
            print("Turn 90 degrees")
            io.set_PWM_dutycycle(PIN_MOTOR1_LEGA, TURN_SPEED)
            io.set_PWM_dutycycle(PIN_MOTOR1_LEGB, 0)
            io.set_PWM_dutycycle(PIN_MOTOR2_LEGA, 0)
            io.set_PWM_dutycycle(PIN_MOTOR2_LEGB, TURN_SPEED)
            time.sleep(TURN_TIME)
            
            # 4. Stop briefly
            print("Stop")
            io.set_PWM_dutycycle(PIN_MOTOR1_LEGA, 0)
            io.set_PWM_dutycycle(PIN_MOTOR2_LEGB, 0)
            time.sleep(0.5)
            
        print("Square path done.")

    except BaseException as ex:
        print("Ending due to exception: %s" % repr(ex))
        traceback.print_exc()
        
    print("Turning off...")
    io.set_PWM_dutycycle(PIN_MOTOR1_LEGA, 0)
    io.set_PWM_dutycycle(PIN_MOTOR1_LEGB, 0)
    io.set_PWM_dutycycle(PIN_MOTOR2_LEGA, 0)
    io.set_PWM_dutycycle(PIN_MOTOR2_LEGB, 0)
    io.stop()