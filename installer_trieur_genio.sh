#!/bin/bash
# Trieur de composants sur la GenioBoard : environnement et icone.
#
# A lancer en utilisateur normal (pas sudo), depuis SSH :
#   ~/Controle_IA_bras_robot/installer_trieur_genio.sh
#   ~/Controle_IA_bras_robot/installer_trieur_genio.sh --retirer
#
# Relancable sans risque. Il ne touche NI a hand_env NI a l'icone du bras :
#   - installe tesseract-ocr et v4l-utils, sans rien mettre a jour d'autre ;
#   - cree ~/trieur_env, un environnement Python a part ;
#   - ecrit l'icone "Trieur de composants" ;
#   - verifie que le modele et sa configuration sont la.
set -euo pipefail

DEPOT="$(cd "$(dirname "$0")" && pwd)"
ENV="$HOME/trieur_env"
BUREAU="$(xdg-user-dir DESKTOP 2>/dev/null || echo "$HOME/Desktop")"
ICONE="$BUREAU/trieur.desktop"
MENU="$HOME/.local/share/applications/trieur.desktop"
export DBUS_SESSION_BUS_ADDRESS="${DBUS_SESSION_BUS_ADDRESS:-unix:path=/run/user/$(id -u)/bus}"

if [ "$(id -u)" = 0 ]; then
    echo "a lancer sans sudo (il le demandera lui-meme)" >&2
    exit 1
fi

if [ "${1:-}" = "--retirer" ]; then
    rm -f "$ICONE" "$MENU"
    rm -rf "$ENV"
    echo "icone et environnement du trieur retires, le bras n'a pas bouge"
    exit 0
fi

echo "== paquets"
if command -v tesseract >/dev/null && command -v v4l2-ctl >/dev/null; then
    echo "   deja la"
else
    sudo apt-get update -q >/dev/null
    # --no-upgrade : la carte est figee, on ajoute sans rien mettre a jour.
    sudo apt-get install -y -q --no-upgrade tesseract-ocr v4l-utils python3-venv >/dev/null
    echo "   $(tesseract --version 2>&1 | head -1)"
fi

echo "== environnement $ENV"
[ -x "$ENV/bin/python3" ] || python3 -m venv "$ENV"
# Memes versions d'OpenCV et de numpy que la demo du bras, validees ici.
"$ENV/bin/python3" -m pip install -q --disable-pip-version-check \
    "numpy==1.26.4" "opencv-contrib-python==4.11.0.86" \
    onnxruntime pytesseract pillow
"$ENV/bin/python3" - <<EOF
import cv2, numpy, onnxruntime, pytesseract, PIL
print("   python ok : opencv %s, numpy %s, onnxruntime %s"
      % (cv2.__version__, numpy.__version__, onnxruntime.__version__))
EOF

echo "== icone"
mkdir -p "$BUREAU" "$(dirname "$MENU")"
cat > "$ICONE" <<EOF
[Desktop Entry]
Type=Application
Name=Trieur de composants
Comment=Demo : reconnaissance des composants Wurth Elektronik
Exec=/usr/bin/python3 $DEPOT/genio_trieur.py
Path=$DEPOT
Icon=system-search
Terminal=false
Categories=Education;
EOF
cp "$ICONE" "$MENU"
chmod +x "$ICONE" "$MENU"
gio set "$ICONE" metadata::trusted true 2>/dev/null \
    && echo "   $ICONE (marquee sure)" \
    || echo "   $ICONE (a autoriser : clic droit, Autoriser le lancement)"

echo "== modele"
manque=0
for f in trieur.onnx config_trieur.json; do
    if [ -f "$HOME/$f" ]; then echo "   ~/$f : ok"
    else echo "   ~/$f : ABSENT, a copier depuis l'UNO Q"; manque=1; fi
done
if [ -f "$HOME/dataset_trieur/_seuils.json" ]; then echo "   seuils de la collecte : ok"
else echo "   ~/dataset_trieur/_seuils.json : ABSENT, a copier depuis l'UNO Q"; manque=1; fi
if [ "$manque" = 0 ]; then echo "fait. Double-clic sur l'icone Trieur de composants."
else echo "installe, mais il manque des fichiers ci-dessus."; fi
