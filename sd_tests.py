import sounddevice as sd

#dev = sd.query_devices(kind='output')

dev = sd.query_devices()

print(dev)