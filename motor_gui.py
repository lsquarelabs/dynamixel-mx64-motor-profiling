"""FastAPI-based Motor Profiling GUI with WebSocket support for high-frequency data streaming."""

from fastapi import FastAPI, WebSocket, WebSocketDisconnect, HTTPException, Request, Body
from fastapi.responses import HTMLResponse
from fastapi.staticfiles import StaticFiles
from fastapi.templating import Jinja2Templates
from typing import Optional, Dict, Any
import asyncio
import json
from pathlib import Path

try:
    from dynamixel_sdk import *
    DYNAMIXEL_AVAILABLE = True
except ImportError:
    print("Warning: dynamixel_sdk not available. Running in simulation-only mode.")
    DYNAMIXEL_AVAILABLE = False

app = FastAPI(title="Motor Profiling GUI")

# Setup templates directory
templates_dir = Path(__file__).parent / "templates"
templates_dir.mkdir(exist_ok=True)
templates = Jinja2Templates(directory=str(templates_dir))

# Global controller instance
controller: Optional['MotorController'] = None


class MotorController:
    """Refactored Dynamixel controller for async WebSocket streaming."""

    def __init__(self, device_name='/dev/ttyUSB0', baudrate=57600, protocol_version=2.0):
        self.DEVICE_NAME = device_name
        self.BAUDRATE = baudrate
        self.PROTOCOL_VERSION = protocol_version

        # Motor IDs
        self.motor_ids = {
            1: "Hip Motor",
            2: "Knee Motor"
        }

        # Control table addresses
        self.ADDR_TORQUE_ENABLE = 64

        # EEPROM Control Table (address, size, name, access)
        self.eeprom_table = [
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

        # RAM Control Table (address, size, name, access)
        self.ram_table = [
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

        self.portHandler = None
        self.packetHandler = None
        self.connected = False

    def connect(self):
        """Initialize connection to Dynamixel motors."""
        if not DYNAMIXEL_AVAILABLE:
            raise Exception("Dynamixel SDK not available")

        try:
            self.portHandler = PortHandler(self.DEVICE_NAME)
            self.packetHandler = PacketHandler(self.PROTOCOL_VERSION)

            # Open port
            if not self.portHandler.openPort():
                raise Exception(f"Failed to open port {self.DEVICE_NAME}")

            # Set baudrate
            if not self.portHandler.setBaudRate(self.BAUDRATE):
                raise Exception(f"Failed to set baudrate to {self.BAUDRATE}")

            self.connected = True
            return {"status": "success", "message": "Connected to motors"}

        except Exception as e:
            self.connected = False
            raise Exception(f"Connection failed: {str(e)}")

    def disconnect(self):
        """Close connection to motors."""
        if self.portHandler and self.connected:
            self.portHandler.closePort()
            self.connected = False
            return {"status": "success", "message": "Disconnected from motors"}
        return {"status": "success", "message": "Already disconnected"}

    def read_value(self, motor_id: int, address: int, size: int) -> Optional[int]:
        """Read value from motor control table."""
        if not self.connected or not self.packetHandler:
            return None

        try:
            if size == 1:
                value, result, error = self.packetHandler.read1ByteTxRx(
                    self.portHandler, motor_id, address
                )
            elif size == 2:
                value, result, error = self.packetHandler.read2ByteTxRx(
                    self.portHandler, motor_id, address
                )
            elif size == 4:
                value, result, error = self.packetHandler.read4ByteTxRx(
                    self.portHandler, motor_id, address
                )
            else:
                return None

            if result == COMM_SUCCESS and error == 0:
                return value
            return None

        except Exception as e:
            print(f"Error reading address {address}: {e}")
            return None

    def format_actual_value(self, name: str, value: int, size: int) -> str:
        """Format value to actual readable format."""
        if value is None:
            return "N/A"

        # Model number formatting
        if name == "Model Number":
            return f"MX-64({self.PROTOCOL_VERSION})"

        # Baud rate formatting
        if name == "Baud Rate":
            baud_rates = {0: "9600", 1: "57600", 2: "115200", 3: "1M", 4: "2M", 5: "3M", 6: "4M", 7: "4.5M"}
            return f"{baud_rates.get(value, str(value))} bps"

        # Return delay time
        if name == "Return Delay Time":
            return f"{value * 2} [μsec]"

        # Operating mode
        if name == "Operating Mode":
            modes = {0: "Current control", 1: "Velocity control", 3: "Position control",
                    4: "Extended position", 5: "Current-based position", 16: "PWM control"}
            return modes.get(value, str(value))

        # Secondary ID
        if name == "Secondary(Shadow) ID":
            return f"Secondary ID {value} disable" if value >= 253 else f"Secondary ID {value}"

        # Protocol type
        if name == "Protocol Type":
            return f"Protocol {value}.0"

        # Homing offset
        if name == "Homing Offset":
            return f"{value * 0.088:.2f} [°]"

        # Moving threshold
        if name == "Moving Threshold":
            return f"{value * 0.229:.2f} [rev/min]"

        # Temperature
        if name == "Temperature Limit" or name == "Present Temperature":
            return f"{value} [°C]"

        # Voltage
        if name in ["Max Voltage Limit", "Min Voltage Limit", "Present Input Voltage"]:
            return f"{value / 10:.2f} [V]"

        # PWM
        if name in ["PWM Limit", "Present PWM", "Goal PWM"]:
            return f"{value * 0.113:.2f} [%]"

        # Current
        if name in ["Current Limit", "Present Current", "Goal Current"]:
            current_ma = value * 2.69 if value < 32768 else (value - 65536) * 2.69
            return f"{current_ma:.2f} [mA]"

        # Velocity
        if name in ["Present Velocity", "Goal Velocity", "Velocity Trajectory", "Profile Velocity"]:
            # Handle signed values for velocity
            vel = value if value < 2147483648 else value - 4294967296
            return f"{vel * 0.229:.2f} [rev/min]"

        # Position
        if name in ["Present Position", "Goal Position", "Position Trajectory"]:
            # Handle signed values for position
            pos = value if value < 2147483648 else value - 4294967296
            return f"{pos * 0.088:.2f} [°]"

        # Acceleration
        if name == "Profile Acceleration":
            return f"{value} [rev/min²]"

        # Torque enable
        if name == "Torque Enable":
            return "ON" if value == 1 else "OFF"

        # LED
        if name == "LED":
            return "ON" if value == 1 else "OFF"

        # Moving
        if name == "Moving":
            return "MOVING" if value == 1 else "STOPPED"

        # Moving Status
        if name == "Moving Status":
            status = []
            if value & 0x01:
                status.append("In-Position")
            if value & 0x02:
                status.append("Instruction Ongoing")
            if value & 0x04:
                status.append("Profile Ongoing")
            return ", ".join(status) if status else "Idle"

        # Hardware Error Status
        if name == "Hardware Error Status":
            errors = []
            if value & 0x01:
                errors.append("Input Voltage")
            if value & 0x02:
                errors.append("Motor Hall Sensor")
            if value & 0x04:
                errors.append("Overheating")
            if value & 0x08:
                errors.append("Motor Encoder")
            if value & 0x10:
                errors.append("Electrical Shock")
            if value & 0x20:
                errors.append("Overload")
            return ", ".join(errors) if errors else "No Error"

        # Status Return Level
        if name == "Status Return Level":
            levels = {0: "No return", 1: "READ only", 2: "All instructions"}
            return levels.get(value, str(value))

        # Registered Instruction
        if name == "Registered Instruction":
            return "Registered" if value == 1 else "None"

        # BUS Watchdog
        if name == "BUS Watchdog":
            return f"{value * 20} [ms]" if value > 0 else "Disabled"

        # Realtime Tick
        if name == "Realtime Tick":
            return f"{value} [ms]"

        # Acceleration Limit
        if name == "Acceleration Limit":
            return f"{value} [rev/min²]"

        # Velocity Limit
        if name == "Velocity Limit":
            return f"{value * 0.229:.2f} [rev/min]"

        # Position Limits
        if name in ["Max Position Limit", "Min Position Limit"]:
            return f"{value * 0.088:.2f} [°]"

        # Shutdown
        if name == "Shutdown":
            errors = []
            if value & 0x01:
                errors.append("Input Voltage")
            if value & 0x02:
                errors.append("Motor Hall Sensor")
            if value & 0x04:
                errors.append("Overheating")
            if value & 0x08:
                errors.append("Motor Encoder")
            if value & 0x10:
                errors.append("Electrical Shock")
            if value & 0x20:
                errors.append("Overload")
            return ", ".join(errors) if errors else "None"

        # Drive Mode
        if name == "Drive Mode":
            modes = []
            if value & 0x01:
                modes.append("Reverse Mode")
            else:
                modes.append("Normal Mode")
            if value & 0x04:
                modes.append("Time-based Profile")
            else:
                modes.append("Velocity-based Profile")
            return ", ".join(modes)

        # Default
        return str(value)

    async def get_motor_data(self, motor_id: int) -> Dict[str, Any]:
        """Get all motor data for display."""
        if not self.connected:
            return {"error": "Not connected"}

        data = []

        # Read EEPROM values
        for addr, size, name, access in self.eeprom_table:
            value = self.read_value(motor_id, addr, size)
            if value is not None:
                data.append({
                    "address": addr,
                    "item": name,
                    "decimal": value,
                    "hex": f"0x{value:0{size*2}X}",
                    "actual": self.format_actual_value(name, value, size)
                })

        # Read RAM values
        for addr, size, name, access in self.ram_table:
            value = self.read_value(motor_id, addr, size)
            if value is not None:
                data.append({
                    "address": addr,
                    "item": name,
                    "decimal": value,
                    "hex": f"0x{value:0{size*2}X}",
                    "actual": self.format_actual_value(name, value, size)
                })

        return {
            "motor_id": motor_id,
            "motor_name": self.motor_ids.get(motor_id, f"Motor {motor_id}"),
            "data": data
        }


@app.get("/", response_class=HTMLResponse)
async def get_index(request: Request):
    """Serve the main HTML page."""
    return templates.TemplateResponse("index.html", {"request": request})


@app.post("/api/connect")
async def connect_motors():
    """Connect to Dynamixel motors."""
    global controller

    try:
        if controller is None:
            controller = MotorController()

        result = controller.connect()
        return result
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))


@app.post("/api/disconnect")
async def disconnect_motors():
    """Disconnect from motors."""
    global controller

    if controller:
        result = controller.disconnect()
        return result
    return {"status": "success", "message": "No active connection"}


@app.websocket("/ws/motor/{motor_id}")
async def websocket_motor_stream(websocket: WebSocket, motor_id: int):
    """WebSocket endpoint for streaming motor data."""
    await websocket.accept()

    try:
        while True:
            if controller and controller.connected:
                # Get motor data
                data = await controller.get_motor_data(motor_id)

                # Send to client
                await websocket.send_json(data)

                # Control update rate - 50Hz for smooth live graphs
                await asyncio.sleep(0.02)  # 50Hz reading rate
            else:
                await websocket.send_json({"error": "Not connected to motors"})
                await asyncio.sleep(1)

    except WebSocketDisconnect:
        print(f"Client disconnected from motor {motor_id} stream")
    except Exception as e:
        print(f"WebSocket error: {e}")
        await websocket.close()


@app.get("/api/motors")
async def get_available_motors():
    """Get list of available motors."""
    return {
        "motors": [
            {"id": 1, "name": "Hip Motor"},
            {"id": 2, "name": "Knee Motor"}
        ]
    }


@app.get("/api/motor/{motor_id}/config")
async def get_motor_config(motor_id: int):
    """Get EEPROM and RAM configuration for a specific motor."""
    global controller

    if not controller or not controller.connected:
        raise HTTPException(status_code=400, detail="Not connected to motors")

    try:
        data = []

        # Read EEPROM values
        for addr, size, name, access in controller.eeprom_table:
            value = controller.read_value(motor_id, addr, size)
            if value is not None:
                data.append({
                    "address": addr,
                    "item": name,
                    "decimal": value,
                    "hex": f"0x{value:0{size*2}X}",
                    "actual": controller.format_actual_value(name, value, size)
                })

        # Read specific RAM values (PID gains and feedforward gains)
        ram_addresses_to_read = [
            (76, 2, "Velocity I Gain"),
            (78, 2, "Velocity P Gain"),
            (80, 2, "Position D Gain"),
            (82, 2, "Position I Gain"),
            (84, 2, "Position P Gain"),
            (88, 2, "Feedforward 2nd Gain"),
            (90, 2, "Feedforward 1st Gain"),
        ]

        for addr, size, name in ram_addresses_to_read:
            value = controller.read_value(motor_id, addr, size)
            if value is not None:
                data.append({
                    "address": addr,
                    "item": name,
                    "decimal": value,
                    "hex": f"0x{value:0{size*2}X}",
                    "actual": controller.format_actual_value(name, value, size)
                })

        return data
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))


@app.post("/api/motor/{motor_id}/config")
async def update_motor_config(motor_id: int, payload: Dict[str, Any] = Body(...)):
    """Update EEPROM configuration for a specific motor."""
    global controller

    if not controller or not controller.connected:
        raise HTTPException(status_code=400, detail="Not connected to motors")

    try:
        updates = payload.get('updates', [])

        for update in updates:
            address = update['address']
            value = update['value']
            size = update['size']

            # Write value to motor
            if size == 1:
                result, error = controller.packetHandler.write1ByteTxRx(
                    controller.portHandler, motor_id, address, value
                )
            elif size == 2:
                result, error = controller.packetHandler.write2ByteTxRx(
                    controller.portHandler, motor_id, address, value
                )
            elif size == 4:
                result, error = controller.packetHandler.write4ByteTxRx(
                    controller.portHandler, motor_id, address, value
                )
            else:
                continue

            if result != COMM_SUCCESS or error != 0:
                raise HTTPException(
                    status_code=500,
                    detail=f"Failed to write address {address}: {controller.packetHandler.getTxRxResult(result)}"
                )

        return {"status": "success", "message": "Configuration updated successfully"}
    except HTTPException:
        raise
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))


@app.post("/api/motor/{motor_id}/position")
async def set_motor_position(motor_id: int, payload: Dict[str, Any] = Body(...)):
    """Set goal position for a specific motor."""
    global controller

    if not controller or not controller.connected:
        raise HTTPException(status_code=400, detail="Not connected to motors")

    try:
        position = payload.get('position')
        if position is None:
            raise HTTPException(status_code=400, detail="Position value required")

        # Clamp position to valid range
        position = max(0, min(4095, int(position)))

        # First, check if torque is enabled
        torque_enabled, result, error = controller.packetHandler.read1ByteTxRx(
            controller.portHandler, motor_id, 64
        )

        if result == COMM_SUCCESS:
            print(f"Motor {motor_id} torque status: {torque_enabled}")
            if torque_enabled == 0:
                print(f"Warning: Motor {motor_id} torque is disabled. Position commands may not work.")

        # Check operating mode
        operating_mode, result, error = controller.packetHandler.read1ByteTxRx(
            controller.portHandler, motor_id, 11
        )

        if result == COMM_SUCCESS:
            print(f"Motor {motor_id} operating mode: {operating_mode}")
            if operating_mode not in [3, 4, 5]:  # Position control modes
                print(f"Warning: Motor {motor_id} is not in position control mode (current: {operating_mode})")

        # Write position to Goal Position register (address 116, 4 bytes)
        print(f"Attempting to write position {position} to motor {motor_id} at address 116")
        dxl_comm_result, dxl_error = controller.packetHandler.write4ByteTxRx(
            controller.portHandler, motor_id, 116, position
        )

        if dxl_comm_result != COMM_SUCCESS:
            error_msg = controller.packetHandler.getTxRxResult(dxl_comm_result)
            print(f"Failed to set position - Comm error: {error_msg}")
            raise HTTPException(status_code=500, detail=f"Communication failed: {error_msg}")

        if dxl_error != 0:
            error_msg = controller.packetHandler.getRxPacketError(dxl_error)
            print(f"Failed to set position - Packet error: {error_msg}")
            raise HTTPException(status_code=500, detail=f"Packet error: {error_msg}")

        print(f"Successfully set motor {motor_id} position to {position}")

        # Read back the goal position to verify
        read_position, result, error = controller.packetHandler.read4ByteTxRx(
            controller.portHandler, motor_id, 116
        )
        if result == COMM_SUCCESS:
            print(f"Verified Goal Position: {read_position}")

        return {"status": "success", "message": f"Position set to {position}", "position": position}
    except HTTPException:
        raise
    except Exception as e:
        print(f"Exception in set_motor_position: {e}")
        raise HTTPException(status_code=500, detail=str(e))


@app.post("/api/motor/{motor_id}/torque")
async def set_motor_torque(motor_id: int, payload: Dict[str, Any] = Body(...)):
    """Enable or disable torque for a specific motor."""
    print(f"Torque endpoint called for motor {motor_id} with payload: {payload}")
    global controller

    if not controller or not controller.connected:
        print("Error: Controller not connected")
        raise HTTPException(status_code=400, detail="Not connected to motors")

    try:
        enable = payload.get('enable', True)
        torque_value = 1 if enable else 0
        print(f"Setting torque to {torque_value} (enable={enable})")

        # Write torque enable register (address 64, 1 byte)
        dxl_comm_result, dxl_error = controller.packetHandler.write1ByteTxRx(
            controller.portHandler, motor_id, 64, torque_value
        )

        if dxl_comm_result != COMM_SUCCESS:
            error_msg = controller.packetHandler.getTxRxResult(dxl_comm_result)
            print(f"Failed to set torque - Comm error: {error_msg}")
            raise HTTPException(status_code=500, detail=f"Communication failed: {error_msg}")

        if dxl_error != 0:
            error_msg = controller.packetHandler.getRxPacketError(dxl_error)
            print(f"Failed to set torque - Packet error: {error_msg}")
            raise HTTPException(status_code=500, detail=f"Packet error: {error_msg}")

        status = "enabled" if enable else "disabled"
        print(f"Successfully {status} torque for motor {motor_id}")
        return {"status": "success", "message": f"Torque {status}", "enabled": enable}
    except HTTPException:
        raise
    except Exception as e:
        print(f"Exception in set_motor_torque: {e}")
        raise HTTPException(status_code=500, detail=str(e))


@app.post("/api/motor/{motor_id}/fast_mode")
async def set_motor_fast_mode(motor_id: int, payload: Dict[str, Any] = Body(...)):
    """Set motor to fast response mode (high velocity and acceleration)."""
    print(f"Fast mode endpoint called for motor {motor_id} with payload: {payload}")
    global controller

    if not controller or not controller.connected:
        print("Error: Controller not connected")
        raise HTTPException(status_code=400, detail="Not connected to motors")

    try:
        enable = payload.get('enable', True)

        if enable:
            # Set Profile Velocity (address 112, 4 bytes)
            # Max value: use high velocity for fast movement (e.g., 500-1000)
            profile_velocity = 1000
            dxl_comm_result, dxl_error = controller.packetHandler.write4ByteTxRx(
                controller.portHandler, motor_id, 112, profile_velocity
            )

            if dxl_comm_result != COMM_SUCCESS or dxl_error != 0:
                raise HTTPException(status_code=500, detail="Failed to set profile velocity")

            # Set Profile Acceleration (address 108, 4 bytes)
            # Max value: use high acceleration for fast response (e.g., 500-1000)
            profile_acceleration = 1000
            dxl_comm_result, dxl_error = controller.packetHandler.write4ByteTxRx(
                controller.portHandler, motor_id, 108, profile_acceleration
            )

            if dxl_comm_result != COMM_SUCCESS or dxl_error != 0:
                raise HTTPException(status_code=500, detail="Failed to set profile acceleration")

            print(f"Motor {motor_id} set to fast mode: velocity={profile_velocity}, acceleration={profile_acceleration}")
            return {
                "status": "success",
                "message": "Fast mode enabled",
                "profile_velocity": profile_velocity,
                "profile_acceleration": profile_acceleration
            }
        else:
            # Set to slower, smoother mode
            profile_velocity = 200
            profile_acceleration = 100

            dxl_comm_result, dxl_error = controller.packetHandler.write4ByteTxRx(
                controller.portHandler, motor_id, 112, profile_velocity
            )
            if dxl_comm_result != COMM_SUCCESS or dxl_error != 0:
                raise HTTPException(status_code=500, detail="Failed to set profile velocity")

            dxl_comm_result, dxl_error = controller.packetHandler.write4ByteTxRx(
                controller.portHandler, motor_id, 108, profile_acceleration
            )
            if dxl_comm_result != COMM_SUCCESS or dxl_error != 0:
                raise HTTPException(status_code=500, detail="Failed to set profile acceleration")

            print(f"Motor {motor_id} set to normal mode: velocity={profile_velocity}, acceleration={profile_acceleration}")
            return {
                "status": "success",
                "message": "Normal mode enabled",
                "profile_velocity": profile_velocity,
                "profile_acceleration": profile_acceleration
            }
    except HTTPException:
        raise
    except Exception as e:
        print(f"Exception in set_motor_fast_mode: {e}")
        raise HTTPException(status_code=500, detail=str(e))


@app.post("/api/motor/{motor_id}/operating_mode")
async def set_motor_operating_mode(motor_id: int, payload: Dict[str, Any] = Body(...)):
    """Set motor operating mode to position control."""
    print(f"Operating mode endpoint called for motor {motor_id} with payload: {payload}")
    global controller

    if not controller or not controller.connected:
        print("Error: Controller not connected")
        raise HTTPException(status_code=400, detail="Not connected to motors")

    try:
        mode = payload.get('mode', 3)  # Default to position control (3)

        # Valid modes:
        # 0 = Current Control Mode
        # 1 = Velocity Control Mode
        # 3 = Position Control Mode (default)
        # 4 = Extended Position Control Mode
        # 5 = Current-based Position Control Mode
        # 16 = PWM Control Mode

        # Check if torque is enabled - must disable to change operating mode
        torque_enabled, result, error = controller.packetHandler.read1ByteTxRx(
            controller.portHandler, motor_id, 64
        )

        torque_was_enabled = False
        if result == COMM_SUCCESS and torque_enabled == 1:
            torque_was_enabled = True
            print(f"Torque is enabled, disabling temporarily to change operating mode")
            # Disable torque
            dxl_comm_result, dxl_error = controller.packetHandler.write1ByteTxRx(
                controller.portHandler, motor_id, 64, 0
            )
            if dxl_comm_result != COMM_SUCCESS or dxl_error != 0:
                raise HTTPException(status_code=500, detail="Failed to disable torque")

        # Write operating mode (address 11, 1 byte)
        print(f"Setting operating mode to {mode}")
        dxl_comm_result, dxl_error = controller.packetHandler.write1ByteTxRx(
            controller.portHandler, motor_id, 11, mode
        )

        if dxl_comm_result != COMM_SUCCESS:
            error_msg = controller.packetHandler.getTxRxResult(dxl_comm_result)
            print(f"Failed to set operating mode - Comm error: {error_msg}")
            raise HTTPException(status_code=500, detail=f"Communication failed: {error_msg}")

        if dxl_error != 0:
            error_msg = controller.packetHandler.getRxPacketError(dxl_error)
            print(f"Failed to set operating mode - Packet error: {error_msg}")
            raise HTTPException(status_code=500, detail=f"Packet error: {error_msg}")

        # Re-enable torque if it was enabled
        if torque_was_enabled:
            print(f"Re-enabling torque")
            dxl_comm_result, dxl_error = controller.packetHandler.write1ByteTxRx(
                controller.portHandler, motor_id, 64, 1
            )
            if dxl_comm_result != COMM_SUCCESS or dxl_error != 0:
                print(f"Warning: Failed to re-enable torque")

        # Verify the mode was set
        read_mode, result, error = controller.packetHandler.read1ByteTxRx(
            controller.portHandler, motor_id, 11
        )

        mode_names = {
            0: "Current Control",
            1: "Velocity Control",
            3: "Position Control",
            4: "Extended Position Control",
            5: "Current-based Position Control",
            16: "PWM Control"
        }

        mode_name = mode_names.get(read_mode, f"Unknown ({read_mode})")

        if result == COMM_SUCCESS:
            print(f"Operating mode verified: {read_mode} ({mode_name})")
            return {
                "status": "success",
                "message": f"Operating mode set to {mode_name}",
                "mode": read_mode,
                "mode_name": mode_name,
                "torque_re_enabled": torque_was_enabled
            }
        else:
            raise HTTPException(status_code=500, detail="Failed to verify operating mode")

    except HTTPException:
        raise
    except Exception as e:
        print(f"Exception in set_motor_operating_mode: {e}")
        raise HTTPException(status_code=500, detail=str(e))


@app.get("/api/motor/{motor_id}/operating_mode")
async def get_motor_operating_mode(motor_id: int):
    """Get current motor operating mode."""
    global controller

    if not controller or not controller.connected:
        raise HTTPException(status_code=400, detail="Not connected to motors")

    try:
        # Read operating mode (address 11, 1 byte)
        read_mode, result, error = controller.packetHandler.read1ByteTxRx(
            controller.portHandler, motor_id, 11
        )

        if result != COMM_SUCCESS:
            raise HTTPException(status_code=500, detail="Failed to read operating mode")

        mode_names = {
            0: "Current Control",
            1: "Velocity Control",
            3: "Position Control",
            4: "Extended Position Control",
            5: "Current-based Position Control",
            16: "PWM Control"
        }

        mode_name = mode_names.get(read_mode, f"Unknown ({read_mode})")

        return {
            "status": "success",
            "mode": read_mode,
            "mode_name": mode_name
        }

    except HTTPException:
        raise
    except Exception as e:
        print(f"Exception in get_motor_operating_mode: {e}")
        raise HTTPException(status_code=500, detail=str(e))


if __name__ == "__main__":
    import uvicorn
    uvicorn.run(app, host="0.0.0.0", port=8000)
