# Smart Parking System

ESP32 smart parking with a Spring Boot backend and a web dashboard (User and Admin). No database: counters are stored in the ESP32 flash (Preferences/NVS).

- 2 blocks (A, B), 6 spaces each, capacity 12
- 6 ultrasonic sensors: ENTRY, EXIT, A_IN, A_OUT, B_IN, B_OUT
- One shared servo gate, LCD 20x4, LEDs and a buzzer

## Structure

| Folder | Content |
|---|---|
| `firmware/Smart_Parking_Net` | ESP32 sketch (Arduino IDE) with the WiFi link |
| `backend` | Spring Boot (Java 17, Maven) serving the API and the dashboard on port 8080 |
| `dashboard-demo` | Single HTML file of the dashboard with simulated data, no server needed |

## Run the backend

```
cd backend
mvn spring-boot:run
```

Open `http://localhost:8080`.

`src/main/resources/application.properties`:

| `parking.data-source` | Meaning |
|---|---|
| `none` | No device connected, zeros and Offline |
| `test` | Sample data (A=4, B=3), counter buttons work on it |
| `real` | Reports from the ESP32 |

Change `parking.admin-password` and `parking.device-key` before using it outside a demo.

## Flash the ESP32

1. In `firmware/Smart_Parking_Net` copy `secrets.example.h` to `secrets.h`.
2. Fill in your WiFi name, password and the IP address of the computer running the backend (`ipconfig`, IPv4 Address).
3. `DEVICE_KEY` must match `parking.device-key` in `application.properties`.
4. Open `Smart_Parking_Net.ino` in Arduino IDE, select the ESP32 board and upload. Serial Monitor: 115200.
5. Set `parking.data-source=real` and restart the backend.

`secrets.h` is ignored by git, so your WiFi password is never committed.

## Dashboard demo

Open `dashboard-demo/index.html` in a browser. The data is simulated and labelled DEMO DATA.
