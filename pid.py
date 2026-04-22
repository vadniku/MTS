import random
import matplotlib.pyplot as plt


# PID параметры
Kp = 3.0
Ki = 0.1
Kd = 1

integral = 0.0
pError = 0.0

# Комплементарный фильтр параметр
alpha = 0.98

# Базовая скорость моторов
motor_base_speed = 100

# Инициализация гироскопа и акселерометра (симуляция)
gyro_angle = 0.0
acc_angle = 0.0
initial_gyro_angle = gyro_angle
need_angle = 100.0 #в каком направлении должен ехать робот

# Для графика
gyro_history = []
left_motor_history = []
right_motor_history = []

# Функции
def complementary_filter(gyro_rate, acc_angle, dt, prev_angle):
    return alpha * (prev_angle + gyro_rate * dt) + (1 - alpha) * acc_angle

def computePID(setpoint, input_val, dt):
    global integral, pError
    error = setpoint - input_val
    derivative = (error - pError) / dt
    pError = error
    integral += error * dt
    return error * Kp + integral * Ki + derivative * Kd

# Симуляция движения робота
while(abs(gyro_angle - need_angle) > 0.05):
    dt = 0.1

    # Вычисляем корректировку PID
    correction = computePID(need_angle, gyro_angle, dt)
    max_correction = 30  
    correction = max(-max_correction, min(max_correction, correction)) #ограничение, чтобы не было резких скачков

    # Вычисляем скорости моторов
    left_motor = max(0, min(100, motor_base_speed - correction))
    right_motor = max(0, min(100, motor_base_speed + correction))

    # Симуляция влияния разницы скоростей на угол гироскопа
    motor_diff = right_motor - left_motor
    drift = random.uniform(-0.2, 0.2)  # случайный дрейф
    gyro_rate = motor_diff * 0.05 + drift  # изменение угла от моторов и дрейфа
    acc_angle = gyro_angle + random.uniform(-0.1, 0.1)  # акселерометр с шумом

    # Фильтруем угол через комплементарный фильтр
    filtered_angle = complementary_filter(gyro_rate, acc_angle, dt, gyro_angle)
    gyro_angle = filtered_angle

    # Сохраняем данные для графика(можно убрать)
    gyro_history.append(gyro_angle)
    left_motor_history.append(left_motor)
    right_motor_history.append(right_motor)

# Построение графика (можно убрать)
plt.figure(figsize=(12,6))
plt.plot(gyro_history, label='Gyro angle (°)', color='blue')
plt.plot(left_motor_history, label='Left motor speed', color='green')
plt.plot(right_motor_history, label='Right motor speed', color='red')
plt.xlabel('Step')
plt.ylabel('Angle / Motor speed')
plt.title('PID + Complementary Filter Simulation')
plt.legend()
plt.grid(True)
plt.show()

# Вывод разницы между начальным и конечным углом гироскопа(можно убрать)
angle_difference = gyro_angle - initial_gyro_angle
print(f"Initial gyro angle: {initial_gyro_angle:.2f}°")
print(f"Final gyro angle: {gyro_angle:.2f}°")
print(f"Difference: {angle_difference:.2f}°")
