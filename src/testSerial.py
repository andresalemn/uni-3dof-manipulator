import time

def wait_for_response(serial, timeout=5):
    start_time = time.time()
    while time.time() - start_time < timeout:
        response = serial.readline().strip().decode('utf-8')
        if response:
            return response
    return None

def test_serial(arduino, qA, qB, qC):
    sArduino = b''

    # Convert float values to strings and create the command string
    angles = 'A{:.2f}B{:.2f}C{:.2f}\n'.format(qA, qB, qC)
    print(angles)

    # Encode the string and send it to the Arduino
    arduino.write(angles.encode())

    # Wait for the Arduino response
    sArduino = wait_for_response(arduino)
    if sArduino is not None:
        print("\nReceived response:", sArduino)
    else:
        print("\nNo response received within the specified timeout.")
