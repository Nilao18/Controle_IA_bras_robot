#!/bin/bash
# Bureau de demonstration de la GenioBoard (Ubuntu 24.04, GNOME sous Wayland).
# Pendant de installer_bureau.sh, qui vise l'UNO Q (Debian, XFCE, LightDM).
#
# A lancer en utilisateur normal (pas sudo), depuis SSH ou le bureau :
#   ~/Controle_IA_bras_robot/installer_bureau_genio.sh
#   ~/Controle_IA_bras_robot/installer_bureau_genio.sh --retirer
#
# Relancable sans risque. Ce qu'il fait, et rien d'autre :
#   - installe les liaisons GTK 4 et WebKit 6.0 pour le Python du systeme
#     (deja la sur l'image Grinn 1.0.0 ; apt ne fait alors rien) ;
#   - ecrit l'icone ~/Desktop/bras-robot.desktop, marquee sure pour que GNOME
#     la lance d'un double-clic, et sa copie dans le menu des applications ;
#   - ecran jamais eteint ni verrouille, carte jamais en veille ;
#   - session ouverte automatiquement au demarrage (GDM, demande sudo).
set -euo pipefail

DEPOT="$(cd "$(dirname "$0")" && pwd)"
BUREAU="$(xdg-user-dir DESKTOP 2>/dev/null || echo "$HOME/Desktop")"
ICONE="$BUREAU/bras-robot.desktop"
MENU="$HOME/.local/share/applications/bras-robot.desktop"
GDM="${GDM_CONF:-/etc/gdm3/custom.conf}"   # remplacable pour les essais

# Depuis SSH, gsettings et gio ne trouvent pas la session du bureau sans ca.
export DBUS_SESSION_BUS_ADDRESS="${DBUS_SESSION_BUS_ADDRESS:-unix:path=/run/user/$(id -u)/bus}"

if [ "$(id -u)" = 0 ]; then
    echo "a lancer sans sudo (il le demandera lui-meme)" >&2
    exit 1
fi

if [ "${1:-}" = "--retirer" ]; then
    rm -f "$ICONE" "$MENU"
    echo "icone retiree (reglages d'ecran et connexion automatique laisses)"
    exit 0
fi

echo "== paquets"
sudo apt-get install -y -q gir1.2-gtk-4.0 gir1.2-webkit-6.0 >/dev/null
if ! /usr/bin/python3 -c "import gi; gi.require_version('Gtk','4.0'); gi.require_version('WebKit','6.0'); from gi.repository import Gtk, WebKit"; then
    echo "   GTK 4 ou WebKit 6.0 introuvables pour /usr/bin/python3 : arret" >&2
    exit 1
fi
echo "   GTK 4 et WebKit 6.0 : ok"

echo "== icone"
mkdir -p "$BUREAU" "$(dirname "$MENU")"
cat > "$ICONE" <<EOF
[Desktop Entry]
Type=Application
Name=Bras robot
Comment=Demo : bras pilote a la main par MediaPipe, simulateur en plein ecran
Exec=/usr/bin/python3 $DEPOT/genio_lanceur.py
Path=$DEPOT
Icon=camera-web
Terminal=false
Categories=Education;
EOF
cp "$ICONE" "$MENU"
chmod +x "$ICONE" "$MENU"
# Sans ce marquage, GNOME affiche l'icone mais refuse de la lancer.
gio set "$ICONE" metadata::trusted true 2>/dev/null \
    && echo "   $ICONE (marquee sure)" \
    || echo "   $ICONE (a autoriser : clic droit, Autoriser le lancement)"

echo "== ecran"
gsettings set org.gnome.desktop.session idle-delay 0
gsettings set org.gnome.desktop.screensaver lock-enabled false
gsettings set org.gnome.settings-daemon.plugins.power sleep-inactive-ac-type 'nothing'
echo "   jamais eteint, jamais verrouille, jamais en veille"

echo "== connexion automatique"
if grep -q '^AutomaticLoginEnable=true' "$GDM" && grep -q "^AutomaticLogin=$USER\$" "$GDM"; then
    echo "   deja active pour $USER"
else
    sudo sed -i "s/^#\? *AutomaticLoginEnable *=.*/AutomaticLoginEnable=true/; s/^#\? *AutomaticLogin *=.*/AutomaticLogin=$USER/" "$GDM"
    echo "   activee pour $USER (effet au prochain demarrage)"
fi

echo "fait. Double-clic sur l'icone Bras robot du bureau."
