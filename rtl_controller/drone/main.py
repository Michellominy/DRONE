import time
import logging
import sys
import os
import csv

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '../..')))

from common.zeroMQManager import zeroMQServer, ZeroMQSubscriber
from common.constants import BASE_STATION_IP
from rtl_controller.drone.drone import Drone

zeroMQServer.setLogger()
logger = logging.getLogger()
logger.setLevel(logging.DEBUG)

drone = Drone()

input_throttle_subscriber = ZeroMQSubscriber(host=BASE_STATION_IP, topic="throttle", callback=drone.update_input_throttle_callback)


if __name__ == "__main__":
    input("Press key to start ...")

    try:
        drone.start()
        print("Press Ctrl+C to stop.")
#         input("Press Key to start Tuning loop")

        tuner_timer = time.time()
        telemetry_timer = time.time()
        while True:
            if time.time() - tuner_timer > 0.5:
                drone.process_tuning_tick()
                tuner_timer = time.time()
                
            if time.time() - telemetry_timer > 0.5:
                drone.send_telemetry()
                telemetry_timer = time.time()
                
            
                
    except Exception as e:
        logger.info(f"Exception Occured: {e}")
    except KeyboardInterrupt:
        logger.info("User sent stop signal")
    finally:
        logger.info("Stopping PID loop...")
        drone.stop()
        logger.info("Stopped.")
