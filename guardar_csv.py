
import serial
import csv
import os

# =====================================
# CONFIGURACION
# =====================================

PUERTO = "COM8"
BAUDIOS = 115200
ARCHIVO = "mediciones_FRED.csv"

COLUMNAS = [
    "Tiempo_s",
    "ACS_V", "ACS_A", "ACS_W",
    "INA1_V", "INA1_A", "INA1_W",
    "INA2_V", "INA2_A", "INA2_W",
    "INA3_V", "INA3_A", "INA3_W"
]

# =====================================
# CONEXION ESP32
# =====================================

try:
    with serial.Serial(PUERTO, BAUDIOS, timeout=1) as esp32:

        existe = os.path.exists(ARCHIVO)

        encabezado = (
            not existe or os.path.getsize(ARCHIVO) == 0
        )

        with open(ARCHIVO, "a", newline="", encoding="utf-8") as archivo:

            writer = csv.writer(archivo)

            if encabezado:
                writer.writerow(COLUMNAS)

            print("=====================================")
            print("       MONITOREO DE ENERGIA FrED")
            print("=====================================")
            print("ESP32 conectado")
            print("Puerto:", PUERTO)
            print("Archivo:", ARCHIVO)
            print("Presiona Ctrl+C para terminar")
            print("=====================================")

            contador = 0

            # =====================================
            # LECTURA CONTINUA
            # =====================================

            while True:

                linea = esp32.readline().decode(
                    "utf-8", errors="ignore"
                ).strip()

                # Solo procesar lineas CSV
                if not linea.startswith("CSV,"):
                    continue

                # Ignorar encabezado del ESP32
                if linea.startswith("CSV,Tiempo_s"):
                    continue

                valores = linea.split(",")

                # CSV + 13 valores
                if len(valores) != 14:
                    print("Fila incompleta:", linea)
                    continue

                try:
                    datos = [float(v) for v in valores[1:]]
                except ValueError:
                    print("Datos invalidos:", linea)
                    continue

                # =====================================
                # GUARDAR EN CSV
                # =====================================

                writer.writerow(datos)
                archivo.flush()

                contador += 1

                # =====================================
                # MOSTRAR MEDICIONES EN TERMINAL
                # =====================================

                print()
                print("=====================================")
                print(f"         MEDICION {contador}")
                print("=====================================")

                print(f"Tiempo: {datos[0]:.3f} s")

                print(
                    f"TOTAL | "
                    f"V: {datos[1]:.4f} V | "
                    f"I: {datos[2]:.6f} A | "
                    f"P: {datos[3]:.5f} W"
                )

                print(
                    f"INA1  | "
                    f"V: {datos[4]:.4f} V | "
                    f"I: {datos[5]:.6f} A | "
                    f"P: {datos[6]:.5f} W"
                )

                print(
                    f"INA2  | "
                    f"V: {datos[7]:.4f} V | "
                    f"I: {datos[8]:.6f} A | "
                    f"P: {datos[9]:.5f} W"
                )

                print(
                    f"INA3  | "
                    f"V: {datos[10]:.4f} V | "
                    f"I: {datos[11]:.6f} A | "
                    f"P: {datos[12]:.5f} W"
                )

                print("-------------------------------------")
                print(f"Mediciones guardadas: {contador}")

except KeyboardInterrupt:
    print("\n=====================================")
    print("REGISTRO FINALIZADO")
    print("=====================================")

except serial.SerialException as error:
    print("Error de comunicacion:", error)

except OSError as error:
    print("Error de archivo:", error)

finally:
    print("Finalizando programa...")

    # Abrir CSV automaticamente
    if os.path.exists(ARCHIVO):
        try:
            os.startfile(os.path.abspath(ARCHIVO))
            print("Abriendo archivo CSV...")
        except OSError as error:
            print("No se pudo abrir el archivo:", error)
