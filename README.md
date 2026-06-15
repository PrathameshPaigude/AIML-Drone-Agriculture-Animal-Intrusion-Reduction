# AIML Drone for Agriculture & Animal Intrusion Reduction

## Overview
This repository contains the software stack for an **AI‑powered autonomous drone** designed to monitor agricultural fields and deter animal intrusions. By combining computer vision, deep learning models, and edge processing, the system protects crops while minimizing human-wildlife conflict and manual intervention.

## Repository Structure
```
AIML-Drone-Agriculture-Animal-Intrusion-Reduction/
│
├── drone/                 # Shared drone framework (flight control, core computer vision, AI model loaders)
├── prathamesh.py          # Main entry-point script specific to the agriculture use-case
└── README.md              # Project documentation
```

## Features
- **Real-time Object Detection**: Uses lightweight YOLO models to identify animals and livestock in real-time from the drone's video feed.
- **Autonomous Navigation**: Integrates with flight controllers to sweep fields automatically.
- **Alert System**: Dispatches SMS or email alerts to farmers upon positive intrusion detection.
- **Modular Architecture**: The core `drone` package is hardware-agnostic and can be adapted to various drone builds.

## Setup & Installation

1. **Clone the repository**
   ```bash
   git clone https://github.com/PrathameshPaigude/AIML-Drone-Agriculture-Animal-Intrusion-Reduction.git
   cd AIML-Drone-Agriculture-Animal-Intrusion-Reduction
   ```

2. **Create a virtual environment (Recommended)**
   ```bash
   python -m venv venv
   # On Windows:
   .\venv\Scripts\activate
   # On Linux/macOS:
   source venv/bin/activate
   ```

3. **Install Dependencies**
   ```bash
   pip install -r requirements.txt
   ```
   *(Ensure you have PyTorch or TensorFlow installed per your hardware capabilities for optimal inference speed).*

## Usage
Run the main script to start the system:
```bash
python prathamesh.py
```
*Note: Make sure your drone hardware or simulator is correctly connected and configured before running the script.*

## Contributing
Contributions to improve detection accuracy, flight path algorithms, or UI/UX are highly encouraged.
1. Fork the Project
2. Create your Feature Branch (`git checkout -b feature/AmazingFeature`)
3. Commit your Changes (`git commit -m 'Add some AmazingFeature'`)
4. Push to the Branch (`git push origin feature/AmazingFeature`)
5. Open a Pull Request

## License
Distributed under the MIT License. See `LICENSE` for more information.

---
**Maintained by**: [Prathamesh Paigude](https://github.com/PrathameshPaigude)
