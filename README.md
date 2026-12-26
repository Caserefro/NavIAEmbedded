# NavIA Embedded

Embedded firmware, schematics, and host bridge scripts for **NavIA**, an autonomous Mecanum-wheel mobile robot.

---

## Architecture

1. **High-Level Brain (Raspberry Pi)**: Python WebSocket/UART bridge (`Python Scripts and tests/`), paired with offline voice/LLM processing in [`NavIA_LLM`](https://github.com/Caserefro/NavIA_LLM) and FPGA audio beamforming/TDOA in `FPGA_Audio_DOA` (private repo).
2. **Coprocessor (`NavIAEmbedded/Navia_Coprocessor/`)**: ESP32 FreeRTOS node running a WebSocket server (port `8000`), Mecanum inverse kinematics/odometry, and dual-UART motor bus communication.
3. **Motor Nodes (`NavIAEmbedded/Motor Module/Motor_module_main/`)**: 4x ESP32 FreeRTOS nodes driving `BTS7960` H-bridges with `AS5600` I2C magnetic encoders and cascaded position/velocity PID loops.
4. **Hardware Schematics (`NavIAEmbedded/1.0 Diagrams/`)**: Proteus `.pdsprj` schematics for the central module, motor module, power rail, and intermediate connector.

---

## Setup

1. **Coprocessor Credentials**:
   - Copy `NavIAEmbedded/Navia_Coprocessor/secrets.example.h` to `secrets.h` and set your Wi-Fi credentials and host IP.
2. **Firmware**:
   - Open `Navia_Coprocessor.ino` or `Motor_module_main.ino` in Arduino IDE (ESP32 core).
   - For motor nodes, set `DEVICE_ID` (`1`–`4`) in `MOTOR_MODULE_MAIN.h`.
3. **Python Scripts**:
   ```bash
   cd "Python Scripts and tests"
   pip install -r requirements.txt
   ```
