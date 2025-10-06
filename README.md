# Dynamixel Motor Profiling GUI

A modern, responsive web-based GUI for profiling and configuring Dynamixel MX-64 motors with real-time data visualization and parameter editing capabilities.

![License](https://img.shields.io/badge/license-MIT-blue.svg)
![Python](https://img.shields.io/badge/python-3.8+-blue.svg)

## Installation

### Prerequisites

- Python 3.8 or higher
- [uv](https://github.com/astral-sh/uv) - Fast Python package installer
- Linux/macOS/Windows

### Install uv

First, install `uv` package manager from [Astral](https://github.com/astral-sh/uv):

```bash
# On macOS and Linux
curl -LsSf https://astral.sh/uv/install.sh | sh

# On Windows
powershell -c "irm https://astral.sh/uv/install.ps1 | iex"
```

For more installation options, visit: https://docs.astral.sh/uv/getting-started/installation/

### Clone Repository

```bash
git clone --recurse-submodules <repository-url>
cd <repository-name>
```

If you already cloned without submodules:

```bash
git submodule update --init --recursive
```

### Install Dependencies

Using `uv`:

```bash
# Create virtual environment and install dependencies
uv venv
source .venv/bin/activate  # On Windows: .venv\Scripts\activate
uv pip install -r requirements.txt
```

Traditional method (if preferred):

```bash
python -m venv venv
source venv/bin/activate  # On Windows: venv\Scripts\activate
pip install -r requirements.txt
```

### Install Dynamixel SDK

The Dynamixel SDK is included as a submodule. Install it in editable mode:

```bash
cd DynamixelSDK/python
uv pip install -e .
cd ../..
```

## Usage

### Start the Server

```bash
python motor_gui.py
```

The server will start on `http://localhost:8000` (or `http://0.0.0.0:8000` for network access).

### Access the Web Interface

Open your browser and navigate to:
```
http://localhost:8000
```

### Connect to Motors

1. Click **Connect** button in the header
2. Select a motor from the dropdown
3. View real-time parameter updates in the table

### Edit Motor Configuration

1. Navigate to **Edit Configuration** in the sidebar
2. Modify desired parameters
3. Click **Save Configuration**
4. Review changes in the confirmation modal
5. Click **Approve** to apply changes

### View Real-time Graphs

1. Navigate to **Graphs** in the sidebar
2. Click **Record** to start data collection
3. Hover over graphs to see exact values
4. Click **Stop** to pause recording
5. Click **Clear All** to reset all graphs

## Features

- **Real-time Motor Monitoring**: Live WebSocket-based data streaming at 50Hz
- **Interactive Graphs**: 7 real-time graphs with hover tooltips
  - Position (degrees and raw pulse values)
  - Velocity
  - Current
  - PWM
  - Input Voltage
  - Temperature
- **Parameter Configuration**: Edit EEPROM and RAM control table parameters
  - Communication settings
  - Operation modes
  - PID gains (with actual Kp/Ki/Kd calculations)
  - Limits and safety settings
- **Responsive Design**: Works on all screen sizes
- **Dark/Light Theme**: Toggle between themes with persistent preference
- **Safety Features**: Validation, confirmation modals, and error handling

## Screenshots

### Home Page - Motor Parameters
View real-time motor control table values with decimal, hex, and actual unit conversions.

### Edit Configuration
Modify motor settings with real-time validation and confirmation dialogs.

### Real-time Graphs
Monitor motor performance with interactive, responsive graphs featuring fixed Y-axis ranges and hover tooltips.

## File Structure

```
.
├── motor_gui.py              # FastAPI backend server
├── profile_motor.py          # Motor controller interface
├── requirements.txt          # Python dependencies
├── README.md                 # This file
├── templates/
│   └── index.html            # Single-page web application
└── DynamixelSDK/             # Git submodule
    └── python/               # Python SDK (install with: uv pip install -e .)
```

### Key Files

**`motor_gui.py`**
- FastAPI application with WebSocket support
- RESTful API endpoints for motor control
- Real-time data streaming at 50Hz
- Configuration read/write operations

**`profile_motor.py`**
- Dynamixel SDK wrapper
- Control table definitions (EEPROM and RAM)
- Value conversions and formatting
- Motor communication interface

**`templates/index.html`**
- Responsive single-page application
- Real-time WebSocket client
- Interactive canvas-based graphs
- Dark/light theme support
- Form validation and confirmation modals

## API Documentation

Once the server is running, visit:
- Interactive API docs: `http://localhost:8000/docs`
- Alternative API docs: `http://localhost:8000/redoc`

### Main Endpoints

- `GET /` - Web interface
- `POST /api/connect` - Connect to motors
- `POST /api/disconnect` - Disconnect from motors
- `GET /api/motors` - List available motors
- `WS /ws/motor/{motor_id}` - WebSocket for real-time data
- `GET /api/motor/{motor_id}/config` - Get motor configuration
- `POST /api/motor/{motor_id}/config` - Update motor configuration

## Configuration

### Motor Settings

Edit the motor configuration in `motor_gui.py`:

```python
self.motor_ids = {
    1: "Hip Motor",
    2: "Knee Motor"
}
```

### Connection Parameters

Default settings in `MotorController.__init__()`:

```python
device_name='/dev/ttyUSB0'  # Serial port
baudrate=57600              # Communication speed
protocol_version=2.0        # Dynamixel Protocol 2.0
```

### WebSocket Update Rate

Adjust in `motor_gui.py`:

```python
await asyncio.sleep(0.02)  # 50Hz (20ms interval)
```

## Graph Specifications

All graphs use fixed Y-axis ranges based on MX-64 specifications:

| Graph | Range | Unit |
|-------|-------|------|
| Position (degrees) | -180 to +180 | ° |
| Position (raw) | 0 to 4095 | pulse |
| Velocity | -80 to +80 | rev/min |
| Current | -5500 to +5500 | mA |
| PWM | -100 to +100 | % |
| Voltage | 10 to 15 | V |
| Temperature | 0 to 100 | °C |

## Troubleshooting

### Connection Issues

**Problem**: Cannot connect to motors
```bash
# Check device permissions
sudo chmod 666 /dev/ttyUSB0

# Or add user to dialout group
sudo usermod -aG dialout $USER
# Log out and back in
```

**Problem**: Port already in use
```bash
# Kill process using port 8000
lsof -ti:8000 | xargs kill -9
```

### Import Errors

**Problem**: `ModuleNotFoundError: No module named 'dynamixel_sdk'`

Make sure you installed the Dynamixel SDK submodule:
```bash
cd DynamixelSDK/python
uv pip install -e .
cd ../..
```

### Browser Issues

**Problem**: Graphs not rendering

Clear browser cache and hard refresh:
- Chrome/Edge: `Ctrl+Shift+R` (Windows/Linux) or `Cmd+Shift+R` (macOS)
- Firefox: `Ctrl+F5` (Windows/Linux) or `Cmd+Shift+R` (macOS)

## Development

### Code Style

The project follows PEP 8 guidelines. Format code using:

```bash
uv pip install black
black motor_gui.py profile_motor.py
```

### Adding New Parameters

1. Add to control table in `motor_gui.py`:
```python
self.ram_table.append((address, size, "Parameter Name", "RW"))
```

2. Add conversion in `format_actual_value()`:
```python
if name == "Parameter Name":
    return f"{value * conversion_factor:.2f} [unit]"
```

3. Update graphs if needed in `templates/index.html`

## Contributing

Contributions are welcome! Please:

1. Fork the repository
2. Create a feature branch (`git checkout -b feature/amazing-feature`)
3. Commit your changes (`git commit -m 'Add amazing feature'`)
4. Push to the branch (`git push origin feature/amazing-feature`)
5. Open a Pull Request

## License

This project is licensed under the MIT License - see the LICENSE file for details.

## Acknowledgments

- Built with [FastAPI](https://fastapi.tiangolo.com/)
- Package management by [uv](https://github.com/astral-sh/uv) from [Astral](https://astral.sh/)
- Motor communication via [Dynamixel SDK](https://github.com/ROBOTIS-GIT/DynamixelSDK)
- Documentation based on [ROBOTIS e-Manual](https://emanual.robotis.com/)

## References

- [MX-64 Documentation](mx_64.md)
- [Dynamixel SDK Documentation](https://emanual.robotis.com/docs/en/software/dynamixel/dynamixel_sdk/overview/)
- [FastAPI Documentation](https://fastapi.tiangolo.com/)
- [uv Documentation](https://docs.astral.sh/uv/)

## Support

For issues and questions:
- Open an issue on GitHub
- Refer to the [MX-64 documentation](mx_64.md)
- Check [ROBOTIS Community](https://www.robotis.us/community/)

---

**Note**: This is an open-source educational project. Always follow safety guidelines when working with robotic actuators.
