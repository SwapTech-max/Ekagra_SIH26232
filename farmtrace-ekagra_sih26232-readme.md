# FarmTrace — Low-Cost IoT & Blockchain Agri-Food Traceability

**Team Ekagra** | Smart India Hackathon 2026\
**Problem Statement ID:** `SIH26232` — *Low-Cost IoT Blockchain Nodes for Farm-to-Fork Traceability*\
**Team ID:** `177933` | **Theme:** Agriculture, FoodTech & Rural Development | **Category:** Hardware

[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

## Overview

**FarmTrace** is an open, low-cost IoT and blockchain traceability node built to monitor perishable agricultural produce from farm to market—especially across rural transit routes with unreliable connectivity.

It bridges the gap between basic USB loggers (which lack GPS, offline auto-sync, and tamper protection) and expensive proprietary trackers tied to recurring cloud fees.

### Key Capabilities

* **Dual-Controller Architecture:** Separates sensing (`ESP8266 NodeMCU`) from local storage (`DFR0602 / ESP32` storage bridge + `microSD`) for reliable continuous logging.
* **Offline-First Store-and-Forward:** Saves every reading locally on a microSD card during cellular/Wi-Fi dropouts and automatically syncs via MQTT once connectivity returns.
* **Multi-Level Tamper Evidence:** Combines a physical tamper switch, sequential `SHA-256` hash chaining, and blockchain anchoring.
* **Low-Cost Blockchain Anchoring:** Keeps raw sensor payloads off-chain (SQLite) while anchoring cryptographic proof (batch Merkle roots / hashes) on-chain.
* **Modular & Reusable Hardware:** Designed around off-the-shelf components (`~₹1,900 – ₹3,300`, mid estimate `~₹2,600` per prototype node) so it can be reused across shipments and extended per crop profile.

---

## System Architecture

```text
[ IoT Trace Node ]
  Sensors (DHT22, BMP280, MPU6050, NEO-6M GPS, Tamper Switch, C2H4*)
        │
        ▼
  ESP8266 Main Controller ──► DFR0602 (ESP32) + microSD (Offline Backup)
        │
        │  (Wi-Fi / 4G* via MQTT)
        ▼
[ Python Backend ]
  Validate & Parse ──► SHA-256 Hash Chaining ──► SQLite (Off-Chain Storage)
        │
        ▼
[ Blockchain Anchor & Verification ]
  On-Chain Hash / Merkle Root  ◄──►  Dashboard & QR-Based Verification
```

*\*Planned / modular upgrade components.*

---

## Hardware Bill of Materials (Prototype Estimate)

| Component | Purpose | Approx. Cost (INR) |
| :--- | :--- | :---: |
| **DFR0602 (ESP32)** | Storage bridge & microSD interface | ₹850 |
| **NEO-6M GPS** | Real-time location & timestamping | ₹500 |
| **ESP8266 NodeMCU** | Main sensing & MQTT controller | ₹300 |
| **DHT22** | Temperature & humidity sensing | ₹300 |
| **MPU6050** | Shock, motion & vibration tracking | ₹200 |
| **BMP280** | Atmospheric pressure & temperature | ₹125 |
| **microSD, Switch & Wiring** | Local storage & physical tamper detection | ₹325 |
| **Total (Mid Estimate)** | *Range: ₹1,900 – ₹3,300* | **\~₹2,600** |

### Modular Upgrades (Roadmap)

* **C2H4 Ethylene Sensor:** Ripeness & spoilage gas monitoring for climacteric fruits.
* **Solar Power (5V, 3–10W) + Li-ion Battery:** Extended field autonomy.
* **4G Cellular Module & IP65 Enclosure:** Continuous transit telemetry in harsh conditions.
* **AES-256 Local SD Encryption:** Additional protection for offline records at rest.

---

## Backend & Verification Workflow

1. **Ingestion:** The node publishes sensor readings to the MQTT broker (e.g., topic `trace/node01`).
2. **Validation & Hashing:** A Python backend validates incoming payloads, chains each record using the previous record's `SHA-256` hash, and saves the full record into **SQLite**.
3. **Blockchain Anchoring:** Record hashes / batch Merkle roots are anchored on-chain to prevent silent post-transit tampering.
4. **Verification:** Stakeholders scan a QR code or query the monitoring dashboard to recalculate the `SHA-256` hash and compare it against the on-chain anchor (`VERIFIED` vs. `MODIFIED`).

---

## Project Status

* **Current Stage:** Active working prototype (core sensors, GPS, UART bridge, microSD logging, MQTT-to-Python backend, SQLite storage, SHA-256 chaining, and local blockchain anchoring tested).
* **Companion Work:** Modular control architecture and AI-assisted monitoring for an autonomous farm rover and drone controller.

---

## Getting Started

> **Security Note:** Never commit Wi-Fi credentials, MQTT broker passwords, API keys, or blockchain private keys to this repository. Use environment variables or a local ignored config file.

1. **Clone the repository**

   ```bash
   git clone https://github.com/swapnilintern-dev/Ekagra_SIH26232.git
   cd Ekagra_SIH26232
   ```
2. **Hardware Setup**
   * Flash the firmware to your `ESP8266` and `DFR0602 (ESP32)` modules using Arduino IDE / PlatformIO.
   * Configure your local Wi-Fi and MQTT broker details before uploading.
3. **Backend Setup**
   * Ensure Python 3.x and an MQTT broker (e.g., Mosquitto) are installed.
   * Install dependencies and start the ingestion service and dashboard.

---

## Contributing

Contributions, bug reports, hardware optimizations, and documentation improvements are welcome! Feel free to open an issue or submit a pull request.

## License

This project is licensed under the **MIT License** — see the [LICENSE](LICENSE) file for details.