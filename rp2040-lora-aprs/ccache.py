# Fait passer chaque compilation par ccache s'il est installé : un fichier déjà compilé à l'identique n'est pas refait.
# En `pre:` et sur la commande entière : $CC est remplacé plus tard par la plateforme, et le framework copie cet env.
import shutil

Import("env")  # noqa: F821  (fourni par PlatformIO)

if shutil.which("ccache"):
    for command in ("CCCOM", "CXXCOM"):
        env[command] = "ccache " + env[command]  # noqa: F821
