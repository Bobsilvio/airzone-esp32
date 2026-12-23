# Toglie dal firmware i percorsi del computer che compila (contengono il nome utente):
# i messaggi di errore delle librerie includono __FILE__ con il percorso completo.
import os

Import("env")

home = os.path.expanduser("~")
project = env.subst("$PROJECT_DIR")
flags = [
    "-ffile-prefix-map=%s=pio" % os.path.join(home, ".platformio"),
    "-ffile-prefix-map=%s=home" % home,
    "-ffile-prefix-map=%s=firmware" % project,
]
env.Append(CCFLAGS=flags, ASFLAGS=flags)
