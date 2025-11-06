# 🤖 Robot Bípedo con Estabilización por MPU6050

Este proyecto implementa un **robot bípedo capaz de caminar de forma autónoma** manteniendo el equilibrio mediante retroalimentación sensorial.  
Utiliza un sensor **MPU6050** para detectar la inclinación del cuerpo y ajustar dinámicamente la posición de sus servomotores, permitiendo una marcha más estable.

---

## 🖼️ Vista del Robot

![Robot Bípede](./robot_bipedo.jpg)

> Estructura impresa en 3D con servomotores SG90 y controlado mediante una placa Arduino.

---

## 🛠️ Características Principales

- Control de **6 servomotores** (cadera, rodilla y pie por cada pierna).
- Sensor **MPU6050** para control de equilibrio en tiempo real.
- Sistema de corrección **P (Proporcional)** para mantener la estabilidad.
- Marcha adaptativa: el paso cambia según el grado de inclinación del robot.
- Posición de reposo y corrección automática si se detecta desequilibrio.

---

## 🧩 Componentes Utilizados

| Componente | Cantidad | Descripción |
|-----------|:--------:|-------------|
| Arduino Uno / Nano | 1 | Controlador principal |
| MPU6050 | 1 | Sensor IMU (acelerómetro + giroscopio) |
| Servomotores SG90 | 6 | Movimiento de articulaciones |
| Batería 6V / 4xAA | 1 | Alimentación |
| Soporte / Frame 3D | 1 | Estructura mecánica |

---

## ⚙️ Conexión de Servos

| Articulación | Pin Arduino |
|-------------|------------|
| Cadera Izquierda | 5 |
| Rodilla Izquierda | 6 |
| Pie Izquierdo | 7 |
| Pie Derecho | 8 |
| Rodilla Derecha | 9 |
| Cadera Derecha | 10 |

> El MPU6050 utiliza comunicación I2C → **SDA (A4)** y **SCL (A5)**

---

## 🎛️ Control de Estabilidad

El robot mide la inclinación en X/Y y corrige postura automáticamente:

```cpp
compCadera = constrain(angleY * KP, -15, 15);
compRodilla = constrain(angleX * KP * 0.5, -10, 10);

