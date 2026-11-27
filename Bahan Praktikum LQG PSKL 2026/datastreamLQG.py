import serial
import csv
import time

port = '/dev/ttyUSB0'
baud = 115200            # samakan dengan Serial.begin di Arduino
output_file = 'lqg_theta_log.csv'
max_data = 1000

ser = serial.Serial(port, baud, timeout=1)
time.sleep(2)
ser.reset_input_buffer()  # buang data sampah saat Arduino reset

with open(output_file, 'w', newline='') as file:
    writer = csv.writer(file)
    writer.writerow(['SudutSensor (deg)', 'SudutKF (deg)', 'Estimasi Kecepatan Sudut (deg/s)', 'Torsi u (N.m)'])

    data_count = 0
    print(f"Mulai mengambil {max_data} baris data...")

    try:
        while data_count < max_data:
            line = ser.readline().decode('utf-8', errors='ignore').strip()

            try:
                # format: theta_acc:2.31,theta_kalman:2.18,theta_dot:-4.05,u_feedback:0.1523
                if line.startswith('theta_acc:'):
                    bagian = line.split(',')
                    sensor = float(bagian[0].split(':')[1])
                    kf     = float(bagian[1].split(':')[1])
                    kec    = float(bagian[2].split(':')[1])
                    u      = float(bagian[3].split(':')[1])   # torsi (N.m)

                    writer.writerow([sensor, kf, kec, u])
                    data_count += 1
                    if data_count % 100 == 0:          # print tiap 100 data agar tidak lag
                        print(f"[{data_count}/{max_data}] {sensor}, {kf}, {kec}, {u}")

            except (IndexError, ValueError):
                pass  # lewati baris rusak

        print(f"\nSelesai! {max_data} data disimpan ke {output_file}.")

    except KeyboardInterrupt:
        print(f"\nDihentikan pada data ke-{data_count}.")

    finally:
        ser.close()
        print("Koneksi port serial ditutup.")