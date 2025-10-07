import time
import sys
import numpy as np

# Crazflie library imports
import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.extpos import Extpos

# Scipy import for rotation
from scipy.spatial.transform import Rotation as R

def rpy_to_quaternion(roll, pitch, yaw):
    """
    Convert roll, pitch, yaw (in radians) to quaternion [qx, qy, qz, qw].
    """
    r = R.from_euler('xyz', [roll, pitch, yaw])
    return r.as_quat()  # [qx, qy, qz, qw]


class DroneController:
    """
    A controller class to manage connection, logging, and commands for a single Crazyflie.
    """

    def __init__(self, link_uri):
        """
        Initialize the controller.
        :param link_uri: The URI of the Crazyflie to connect to.
        """
        self.uri = link_uri
        self._cf = Crazyflie(rw_cache='./cache')
        self.scf = None
        self.extpos = None
        self.log_config = None
        self.is_connected = False
        self.latest_data = {}
        
        # Drone parameters
        self.HOVER_THRUST = 42000
        self.DRONE_MASS_KG = 0.027
        self.GRAVITY = 9.81
        self.MAX_ANGLE_DEG = 30
        self.MAX_YAW_RATE_DEG = 200

    def connect(self):
        """
        Connect to the Crazyflie.
        """
        if self.is_connected:
            print("[INFO] Already connected.")
            return

        print(f"[CONTROLLER] Connecting to {self.uri}...")
        try:
            # Re-initialize the base Crazyflie object for a clean connection
            self._cf = Crazyflie(rw_cache='./cache')
            # Use SyncCrazyflie to connect and manage the link
            self.scf = SyncCrazyflie(self.uri, cf=self._cf)
            self.scf.open_link()
            self.is_connected = True
            print("[CONTROLLER] Connected successfully!")
            
            # Setup components that require a connection
            self._setup_components()
        except Exception as e:
            print(f"[ERROR] Connection failed: {e}")
            self.is_connected = False

    def _setup_components(self):
        """
        Sets up logging and other components after a connection is established.
        """
        if not self.is_connected:
            print("[ERROR] Cannot setup components, not connected.")
            return

        # Setup external position sending
        self.extpos = Extpos(self._cf)
        print("[CONTROLLER] External position sender initialized.")

        # Setup logging
        self.log_config = LogConfig(name='StateLog', period_in_ms=100)
        self.log_config.add_variable('stabilizer.roll', 'float')
        self.log_config.add_variable('stabilizer.pitch', 'float')
        self.log_config.add_variable('stabilizer.yaw', 'float')
        self.log_config.add_variable('pm.vbat', 'float')
        
        try:
            self.scf.cf.log.add_config(self.log_config)
            self.log_config.data_received_cb.add_callback(self._log_data_callback)
            self.log_config.start()
            print("[CONTROLLER] Logging configured and started.")
        except Exception as e:
            print(f"[ERROR] Failed to start logging: {e}")

    def _log_data_callback(self, timestamp, data, logconf):
        """Callback from the log API when data arrives."""
        self.latest_data = data

    def warmup(self, duration=2.0):
        """
        Warms up the drone by sending zero thrust commands.
        """
        if not self.is_connected:
            print("[ERROR] Not connected. Cannot send warmup commands.")
            return
            
        print("[CONTROLLER] Warming up motors...")
        start_time = time.time()
        while time.time() - start_time < duration:
            self._cf.commander.send_setpoint(0, 0, 0, 0)
            time.sleep(0.1)
        print("[CONTROLLER] Warmup complete.")

    def send_setpoint(self, roll, pitch, yaw_rate, thrust):
        """
        Sends a setpoint command to the Crazyflie.
        """
        if self.is_connected:
            self._cf.commander.send_setpoint(roll, pitch, yaw_rate, thrust)
        else:
            print("[ERROR] Cannot send setpoint, not connected.")

    def stop_motors(self):
        """
        Stops the motors by sending a zero thrust setpoint. This is more robust
        to ensure the command is received before disconnection.
        """
        print("[CONTROLLER] Stopping motors...")
        if self.is_connected:
            # Send zero thrust for a short duration to ensure it's received
            for _ in range(20):
                self._cf.commander.send_setpoint(0, 0, 0, 0)
                time.sleep(0.02)
        print("[CONTROLLER] Motors stopped.")

    def disconnect(self):
        """
        Disconnects from the Crazyflie and stops logging cleanly.
        """
        if not self.is_connected:
            print("[INFO] Already disconnected.")
            return

        print("[CONTROLLER] Disconnecting...")
        if self.log_config:
            try:
                self.log_config.stop()
            except Exception as e:
                print(f"[ERROR] Failed to stop logging: {e}")
        
        # A small delay before closing the link can help ensure final packets are sent
        time.sleep(0.1)

        if self.scf:
            self.scf.close_link()
            
        self.is_connected = False
        print("[CONTROLLER] Link closed.")


def print_menu():
    """Prints the updated user menu to the console."""
    print("\n--- Crazyflie Command Menu ---")
    print("1: Warm up motors")
    print("2: Connect to Drone")
    print("3: Send hover setpoint (0, 0, 0, 20000)")
    print("4: Stop motors")
    print("5: Disconnect from Drone")
    print("6: Exit")
    print("------------------------------")


def main():
    """
    Main function to run the drone controller with a command-line interface.
    Connection is now manually controlled by the user.
    """
    # URI to the Crazyflie
    URI = 'radio://0/80/2M/E7E7E7E7E7'
    
    # Initialize the low-level drivers
    cflib.crtp.init_drivers()
    
    controller = DroneController(URI)
    # The automatic connection is removed from here.

    try:
        is_running = True
        while is_running:
            print_menu()
            choice = input("Enter your choice: ")

            if choice == '1':
                if controller.is_connected:
                    controller.warmup()
                else:
                    print("[ERROR] Please connect to the drone first (option 2).")
            
            elif choice == '2':
                if not controller.is_connected:
                    controller.connect()
                else:
                    print("[INFO] You are already connected.")

            elif choice == '3':
                if controller.is_connected:
                    print("[COMMAND] Sending hover setpoint continuously. Press Ctrl+C to stop.")
                    try:
                        while True:
                            controller.send_setpoint(0, 0, 0, 20000)
                            time.sleep(0.1)  # Send command every 100ms
                    except KeyboardInterrupt:
                        print("\n[INFO] Stopped sending setpoint. Actively stopping motors.")
                        # *** THIS IS THE FIX ***
                        # Actively stop the motors instead of relying on the timeout.
                        controller.stop_motors()
                        print("[INFO] Motors stopped. Returning to menu.")
                else:
                    print("[ERROR] Please connect to the drone first (option 2).")

            elif choice == '4':
                if controller.is_connected:
                    controller.stop_motors()
                else:
                    print("[ERROR] Please connect to the drone first (option 2).")

            elif choice == '5':
                if controller.is_connected:
                    controller.stop_motors()  # Always stop motors before disconnecting
                    controller.disconnect()
                else:
                    print("[INFO] You are already disconnected.")

            elif choice == '6':
                print("[MAIN] Exiting program...")
                # *** THIS IS THE FIX ***
                # Explicitly disconnect if connected before exiting the loop.
                # This is more robust than relying solely on the final 'finally' block.
                if controller.is_connected:
                    print("[MAIN] Performing final cleanup...")
                    controller.stop_motors()
                    controller.disconnect()
                is_running = False
            
            else:
                print("[WARNING] Invalid choice. Please try again.")

    except KeyboardInterrupt:
        print("\n[MAIN] Keyboard interrupt detected. Shutting down.")
    finally:
        # This is a safety net. It ensures that if the program crashes or is
        # interrupted, it will still try to disconnect cleanly.
        if controller.is_connected:
            print("[MAIN] Cleaning up before exit...")
            controller.stop_motors()
            controller.disconnect()
        print("[MAIN] Shutdown complete.")


if __name__ == '__main__':
    main()

