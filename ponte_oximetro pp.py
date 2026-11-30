import time
import serial
import paho.mqtt.client as mqtt

# --- CONFIGURAÇÕES ---
PORTA_ARDUINO = 'COM8'
VELOCIDADE = 9600
BROKER = 'broker.emqx.io'
PORTA_MQTT = 1883

TOPICO_BPM = 'ufu/oximetro/grupo_izabele/bpm'
TOPICO_SPO2 = 'ufu/oximetro/grupo_izabele/spo2'
TOPICO_LED = 'ufu/oximetro/grupo_izabele/led'

arduino = serial.Serial(PORTA_ARDUINO, VELOCIDADE, timeout=1)
time.sleep(2)

def ao_receber_mensagem(client, userdata, msg):
    comando = msg.payload.decode().strip()
    if comando in ['1', '0']:
        arduino.write(comando.encode())
        print(f"Comando do telemóvel -> LED: {comando}")

cliente_mqtt = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
cliente_mqtt.on_message = ao_receber_mensagem
cliente_mqtt.connect(BROKER, PORTA_MQTT, 60)
cliente_mqtt.subscribe(TOPICO_LED)
cliente_mqtt.loop_start()

print("Conectado na COM8! Coloque o dedo no sensor...")

try:
    while True:
        if arduino.in_waiting > 0:
            linha = arduino.readline().decode('utf-8', errors='ignore').strip()
            if ',' in linha:
                partes = linha.split(',')
                if len(partes) == 2:
                    bpm, spo2 = partes[0], partes[1]
                    cliente_mqtt.publish(TOPICO_BPM, bpm, retain=True)
                    cliente_mqtt.publish(TOPICO_SPO2, spo2, retain=True)
                    print(f"Nuvem atualizada -> BPM: {bpm} | SpO2: {spo2}%")
except KeyboardInterrupt:
    print("Encerrado.")
finally:
    cliente_mqtt.loop_stop()
    arduino.close()
