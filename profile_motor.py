"""Real robot environment for 2-joint leg using DynamixelController."""

from typing import Any, Dict, Optional
import time
import numpy as np

try:
    from dynamixel_sdk import *
    DYNAMIXEL_AVAILABLE = True
except ImportError:
    print("Warning: dynamixel_sdk not available. Running in simulation-only mode.")
    DYNAMIXEL_AVAILABLE = False

np.set_printoptions(precision=4, suppress=True)

class DynamixelController:
    def __init__(self,
        enable_motors=True,
        initial_hip=0.09,
        initial_knee=-0.1
        ):

        self.initial_hip = initial_hip  # radians
        self.initial_knee = initial_knee  # radians

        self.enable_motors = enable_motors and DYNAMIXEL_AVAILABLE
        self._closed = False

        if not self.enable_motors:
            print("DynamixelController: Motors disabled or SDK not available")
            return

        # Dynamixel configuration
        self.ADDR_TORQUE_ENABLE = 64
        self.ADDR_GOAL_POSITION = 116
        self.LEN_GOAL_POSITION = 4
        self.ADDR_PRESENT_POSITION = 132
        self.LEN_PRESENT_POSITION = 4
        self.BAUDRATE = 57600
        self.PROTOCOL_VERSION = 2.0
        self.DEVICENAME = '/dev/ttyUSB0'

        # Motor IDs - hip and knee
        self.HIP_ID = 1  # hipY motor
        self.KNEE_ID = 2  # knee motor

        # Position limits and conversion
        self.DXL_MIN_POSITION = 0
        self.DXL_MAX_POSITION = 4095
        self.DXL_CENTER_POSITION = 2048

        # Simple conversion factors: 0->0, 4096->PI
        self.POSITION_TO_ANGLE = np.pi / 4096.0
        self.ANGLE_TO_POSITION = 4096.0 / np.pi

        self.TORQUE_ENABLE = 1
        self.TORQUE_DISABLE = 0

        self.DXL_1_OFFSET = 2346 - self.initial_hip*self.ANGLE_TO_POSITION  # Offset for hip motor
        self.DXL_2_OFFSET = 767 - self.initial_knee*self.ANGLE_TO_POSITION  # Offset for knee motor

        # Initialize communication
        self._initialize_communication()

    def _initialize_communication(self):
        try:
            self.portHandler = PortHandler(self.DEVICENAME)
            self.packetHandler = PacketHandler(self.PROTOCOL_VERSION)
            self.groupSyncWrite = GroupSyncWrite(
                self.portHandler, self.packetHandler,
                self.ADDR_GOAL_POSITION, self.LEN_GOAL_POSITION
            )
            self.groupSyncRead = GroupSyncRead(
                self.portHandler, self.packetHandler,
                self.ADDR_PRESENT_POSITION, self.LEN_PRESENT_POSITION
            )

            # Open port
            if not self.portHandler.openPort():
                print(f"Failed to open port {self.DEVICENAME}")
                self.enable_motors = False
                return

            # Set baudrate
            if not self.portHandler.setBaudRate(self.BAUDRATE):
                print(f"Failed to set baudrate to {self.BAUDRATE}")
                self.enable_motors = False
                return

            # Enable torque for both motors
            self._enable_torque(self.HIP_ID)
            self._enable_torque(self.KNEE_ID)

            # Add motors to sync read group
            self.groupSyncRead.addParam(self.HIP_ID)
            self.groupSyncRead.addParam(self.KNEE_ID)

            print("DynamixelController: Successfully initialized")

        except Exception as e:
            print(f"DynamixelController initialization failed: {e}")
            self.enable_motors = False

    def _enable_torque(self, motor_id):
        dxl_comm_result, dxl_error = self.packetHandler.write1ByteTxRx(
            self.portHandler, motor_id, self.ADDR_TORQUE_ENABLE, self.TORQUE_ENABLE
        )
        if dxl_comm_result != COMM_SUCCESS:
            print(f"Motor {motor_id} torque enable failed: {self.packetHandler.getTxRxResult(dxl_comm_result)}")
        elif dxl_error != 0:
            print(f"Motor {motor_id} torque enable error: {self.packetHandler.getRxPacketError(dxl_error)}")
        else:
            print(f"Motor {motor_id} torque enabled successfully")

    def angle_to_position(self, hip_angle, knee_angle):
        """Convert joint angle (radians) to Dynamixel position (0-4095)"""
        hip_position = hip_angle * self.ANGLE_TO_POSITION + self.DXL_1_OFFSET
        knee_position = knee_angle * self.ANGLE_TO_POSITION + self.DXL_2_OFFSET
        return int(np.clip(hip_position, self.DXL_MIN_POSITION, self.DXL_MAX_POSITION)), int(np.clip(knee_position, self.DXL_MIN_POSITION, self.DXL_MAX_POSITION))

    def position_to_angle(self, hip_pos, knee_pos):
        """Convert Dynamixel position (0-4095) to joint angle (radians)"""
        hip_angle = (hip_pos - self.DXL_1_OFFSET) * self.POSITION_TO_ANGLE
        knee_angle = (knee_pos - self.DXL_2_OFFSET) * self.POSITION_TO_ANGLE
        return hip_angle, knee_angle

    def read_joint_positions(self):
        """Read current joint positions from real motors and return as angles in radians"""
        if not self.enable_motors:
            return None, None

        try:
            # Read current positions
            dxl_comm_result = self.groupSyncRead.txRxPacket()
            if dxl_comm_result != COMM_SUCCESS:
                print(f"Sync read failed: {self.packetHandler.getTxRxResult(dxl_comm_result)}")
                return None, None

            # Get position data
            hip_position = self.groupSyncRead.getData(self.HIP_ID, self.ADDR_PRESENT_POSITION, self.LEN_PRESENT_POSITION)
            knee_position = self.groupSyncRead.getData(self.KNEE_ID, self.ADDR_PRESENT_POSITION, self.LEN_PRESENT_POSITION)

            # Convert to angles
            hip_angle, knee_angle = self.position_to_angle(hip_position, knee_position)

            return hip_angle, knee_angle

        except Exception as e:
            print(f"Error reading motor positions: {e}")
            return None, None

    def send_joint_commands(self, hip_angle, knee_angle):
        """Send joint angle commands to real motors"""
        if not self.enable_motors:
            return

        try:
            # Convert angles to positions
            hip_position, knee_position = self.angle_to_position(hip_angle, knee_angle)

            print(f"Converted angles to positions - Hip: {hip_angle:.3f}rad -> {hip_position}, Knee: {knee_angle:.3f}rad -> {knee_position}")

            # Prepare position data
            hip_param = [
                DXL_LOBYTE(DXL_LOWORD(hip_position)),
                DXL_HIBYTE(DXL_LOWORD(hip_position)),
                DXL_LOBYTE(DXL_HIWORD(hip_position)),
                DXL_HIBYTE(DXL_HIWORD(hip_position))
            ]

            knee_param = [
                DXL_LOBYTE(DXL_LOWORD(knee_position)),
                DXL_HIBYTE(DXL_LOWORD(knee_position)),
                DXL_LOBYTE(DXL_HIWORD(knee_position)),
                DXL_HIBYTE(DXL_HIWORD(knee_position))
            ]

            # Send commands
            self.groupSyncWrite.addParam(self.HIP_ID, hip_param)
            self.groupSyncWrite.addParam(self.KNEE_ID, knee_param)

            dxl_comm_result = self.groupSyncWrite.txPacket()
            if dxl_comm_result != COMM_SUCCESS:
                print(f"Sync write failed: {self.packetHandler.getTxRxResult(dxl_comm_result)}")

            self.groupSyncWrite.clearParam()

            print(f"Sent commands - Hip: {hip_angle:.3f}rad -> {hip_position}, Knee: {knee_angle:.3f}rad -> {knee_position}")

        except Exception as e:
            print(f"Error sending motor commands: {e}")

    def read_eeprom_control_table(self, motor_id, motor_name):
        """Read and display all EEPROM Control Table values for a motor"""
        if not self.enable_motors:
            print("Motors not enabled, cannot read EEPROM table")
            return

        print(f"\n========== EEPROM Control Table for {motor_name} (ID: {motor_id}) ==========")

        # Define EEPROM addresses with their descriptions
        eeprom_table = [
            (0, 2, "Model Number", "R"),
            (2, 4, "Model Information", "R"),
            (6, 1, "Firmware Version", "R"),
            (7, 1, "ID", "RW"),
            (8, 1, "Baud Rate", "RW"),
            (9, 1, "Return Delay Time", "RW"),
            (10, 1, "Drive Mode", "RW"),
            (11, 1, "Operating Mode", "RW"),
            (12, 1, "Secondary(Shadow) ID", "RW"),
            (13, 1, "Protocol Type", "RW"),
            (20, 4, "Homing Offset", "RW"),
            (24, 4, "Moving Threshold", "RW"),
            (31, 1, "Temperature Limit", "RW"),
            (32, 2, "Max Voltage Limit", "RW"),
            (34, 2, "Min Voltage Limit", "RW"),
            (36, 2, "PWM Limit", "RW"),
            (38, 2, "Current Limit", "RW"),
            (40, 4, "Acceleration Limit", "RW"),
            (44, 4, "Velocity Limit", "RW"),
            (48, 4, "Max Position Limit", "RW"),
            (52, 4, "Min Position Limit", "RW"),
            (63, 1, "Shutdown", "RW"),
        ]

        print(f"{'Address':<8} {'Size':<6} {'Parameter':<20} {'Access':<6} {'Value':<10} {'Hex':<8}")
        print("-" * 65)

        for addr, size, name, access in eeprom_table:
            try:
                if size == 1:
                    value, result, error = self.packetHandler.read1ByteTxRx(self.portHandler, motor_id, addr)
                elif size == 2:
                    value, result, error = self.packetHandler.read2ByteTxRx(self.portHandler, motor_id, addr)
                elif size == 4:
                    value, result, error = self.packetHandler.read4ByteTxRx(self.portHandler, motor_id, addr)

                if result == COMM_SUCCESS and error == 0:
                    hex_val = f"0x{value:0{size*2}X}"
                    print(f"{addr:<8} {size:<6} {name:<20} {access:<6} {value:<10} {hex_val:<8}")
                else:
                    print(f"{addr:<8} {size:<6} {name:<20} {access:<6} {'ERROR':<10} {'-':<8}")

            except Exception as e:
                print(f"{addr:<8} {size:<6} {name:<20} {access:<6} {'ERROR':<10} {'-':<8}")

        print("=" * 65)

    def read_ram_control_table(self, motor_id, motor_name):
        """Read and display RAM Control Table values for a motor"""
        if not self.enable_motors:
            print("Motors not enabled, cannot read RAM table")
            return

        print(f"\n========== RAM Control Table for {motor_name} (ID: {motor_id}) ==========")

        # Define RAM addresses with their descriptions
        ram_table = [
            (64, 1, "Torque Enable", "RW"),
            (65, 1, "LED", "RW"),
            (68, 1, "Status Return Level", "RW"),
            (69, 1, "Registered Instruction", "R"),
            (70, 1, "Hardware Error Status", "R"),
            (76, 2, "Velocity I Gain", "RW"),
            (78, 2, "Velocity P Gain", "RW"),
            (80, 2, "Position D Gain", "RW"),
            (82, 2, "Position I Gain", "RW"),
            (84, 2, "Position P Gain", "RW"),
            (88, 2, "Feedforward 2nd Gain", "RW"),
            (90, 2, "Feedforward 1st Gain", "RW"),
            (98, 1, "BUS Watchdog", "RW"),
            (100, 2, "Goal PWM", "RW"),
            (102, 2, "Goal Current", "RW"),
            (104, 4, "Goal Velocity", "RW"),
            (108, 4, "Profile Acceleration", "RW"),
            (112, 4, "Profile Velocity", "RW"),
            (116, 4, "Goal Position", "RW"),
            (120, 2, "Realtime Tick", "R"),
            (122, 1, "Moving", "R"),
            (123, 1, "Moving Status", "R"),
            (124, 2, "Present PWM", "R"),
            (126, 2, "Present Current", "R"),
            (128, 4, "Present Velocity", "R"),
            (132, 4, "Present Position", "R"),
            (136, 4, "Velocity Trajectory", "R"),
            (140, 4, "Position Trajectory", "R"),
            (144, 2, "Present Input Voltage", "R"),
            (146, 1, "Present Temperature", "R"),
        ]

        print(f"{'Address':<8} {'Size':<6} {'Parameter':<20} {'Access':<6} {'Value':<10} {'Hex':<8} {'Info':<15}")
        print("-" * 80)

        for addr, size, name, access in ram_table:
            try:
                if size == 1:
                    value, result, error = self.packetHandler.read1ByteTxRx(self.portHandler, motor_id, addr)
                elif size == 2:
                    value, result, error = self.packetHandler.read2ByteTxRx(self.portHandler, motor_id, addr)
                elif size == 4:
                    value, result, error = self.packetHandler.read4ByteTxRx(self.portHandler, motor_id, addr)

                if result == COMM_SUCCESS and error == 0:
                    hex_val = f"0x{value:0{size*2}X}"

                    # Add interpretive information for some values
                    info = ""
                    if name == "Torque Enable":
                        info = "ON" if value == 1 else "OFF"
                    elif name == "LED":
                        info = "ON" if value == 1 else "OFF"
                    elif name == "Moving":
                        info = "MOVING" if value == 1 else "STOPPED"
                    elif name == "Present Temperature":
                        info = f"{value}°C"
                    elif name == "Present Input Voltage":
                        info = f"{value/10:.1f}V"
                    elif name == "Present Current":
                        # Convert to mA (assuming 2.69mA per unit for MX series)
                        current_ma = value * 2.69 if value < 32768 else (value - 65536) * 2.69
                        info = f"{current_ma:.0f}mA"
                    elif name == "Operating Mode":
                        modes = {0: "Current", 1: "Velocity", 3: "Position", 4: "Ext.Pos", 5: "Cur.Pos", 16: "PWM"}
                        info = modes.get(value, f"Mode{value}")

                    print(f"{addr:<8} {size:<6} {name:<20} {access:<6} {value:<10} {hex_val:<8} {info:<15}")
                else:
                    print(f"{addr:<8} {size:<6} {name:<20} {access:<6} {'ERROR':<10} {'-':<8} {'-':<15}")

            except Exception as e:
                print(f"{addr:<8} {size:<6} {name:<20} {access:<6} {'ERROR':<10} {'-':<8} {'-':<15}")

        print("=" * 80)

    def print_current_status(self):
        """Print comprehensive status of both motors"""
        print("\n" + "="*80)
        print("DYNAMIXEL CONTROLLER STATUS")
        print("="*80)

        # Read EEPROM tables
        self.read_eeprom_control_table(self.HIP_ID, "Hip Motor")
        self.read_eeprom_control_table(self.KNEE_ID, "Knee Motor")

        # Read RAM tables
        self.read_ram_control_table(self.HIP_ID, "Hip Motor")
        self.read_ram_control_table(self.KNEE_ID, "Knee Motor")

        # Read and display current positions
        hip_angle, knee_angle = self.read_joint_positions()
        if hip_angle is not None:
            hip_pos, knee_pos = self.angle_to_position(hip_angle, knee_angle)
            print(f"\n{'='*80}")
            print(f"CURRENT JOINT POSITIONS")
            print(f"{'='*80}")
            print(f"Hip  (ID {self.HIP_ID}):  Position={hip_pos:4d}, Angle={hip_angle:7.4f} rad ({np.degrees(hip_angle):7.2f}°)")
            print(f"Knee (ID {self.KNEE_ID}): Position={knee_pos:4d}, Angle={knee_angle:7.4f} rad ({np.degrees(knee_angle):7.2f}°)")
            print(f"{'='*80}\n")

    def close(self):
        """Clean up motor connections"""
        if self._closed:
            return

        if self.enable_motors:
            try:
                # Disable torque
                self.packetHandler.write1ByteTxRx(self.portHandler, self.HIP_ID, self.ADDR_TORQUE_ENABLE, self.TORQUE_DISABLE)
                self.packetHandler.write1ByteTxRx(self.portHandler, self.KNEE_ID, self.ADDR_TORQUE_ENABLE, self.TORQUE_DISABLE)

                # Close port
                self.portHandler.closePort()
                print("DynamixelController: Motors disabled and port closed")
            except Exception as e:
                print(f"Error closing DynamixelController: {e}")
            finally:
                self._closed = True
        else:
            self._closed = True


def main():
    """Main function to initialize controller and display status"""
    print("Initializing Dynamixel Controller...")

    # Initialize controller
    controller = DynamixelController(enable_motors=True)

    # Print comprehensive status
    controller.print_current_status()

    # Keep controller ready for further use
    print("\nController is ready for use.")
    print("Call controller.close() when done to disable motors and close connection.")

    return controller


if __name__ == "__main__":
    controller = main()

    # Wait for user input before closing
    input("\nPress Enter to close and disable motors...")
    controller.close()

