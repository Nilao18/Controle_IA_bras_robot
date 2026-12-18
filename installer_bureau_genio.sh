#!/bin/bash
# Bureau de demonstration de la GenioBoard (Ubuntu 24.04, GNOME sous Wayland).
# Pendant de installer_bureau.sh, qui vise l'UNO Q (Debian, XFCE, LightDM).
#
# A lancer en utilisateur normal (pas sudo), depuis SSH ou le bureau :
#   ~/Controle_IA_bras_robot/installer_bureau_genio.sh
#   ~/Controle_IA_bras_robot/installer_bureau_genio.sh --retirer
#   ~/Controle_IA_bras_robot/installer_bureau_genio.sh --reactiver-maj
#
# Relancable sans risque. Ce qu'il fait, et rien d'autre :
#   - installe les liaisons GTK 4 et WebKit 6.0 pour le Python du systeme
#     (deja la sur l'image Grinn 1.0.0 ; apt ne fait alors rien) ;
#   - ecrit l'icone ~/Desktop/bras-robot.desktop, marquee sure pour que GNOME
#     la lance d'un double-clic, et sa copie dans le menu des applications ;
#   - ecran jamais eteint ni verrouille, carte jamais en veille ;
#   - session ouverte automatiquement au demarrage (GDM, demande sudo) ;
#   - mises a jour automatiques coupees : la carte est figee pour la demo.
#     unattended-upgrade s'est lance seul six fois le 9/12 en pleine seance,
#     et une mise a jour peut toucher la bibliotheque Mali ou WebKit, dont le
#     simulateur depend. On met a jour expres, puis on reverifie le simulateur
#     sur le GPU (--reactiver-maj remet tout comme Ubuntu le livre).
set -euo pipefail

DEPOT="$(cd "$(dirname "$0")" && pwd)"
BUREAU="$(xdg-user-dir DESKTOP 2>/dev/null || echo "$HOME/Desktop")"
ICONE="$BUREAU/bras-robot.desktop"
MENU="$HOME/.local/share/applications/bras-robot.desktop"
GDM="${GDM_CONF:-/etc/gdm3/custom.conf}"   # remplacable pour les essais
AUTO_MAJ="${AUTO_MAJ_CONF:-/etc/apt/apt.conf.d/20auto-upgrades}"
NOTIF="$HOME/.config/autostart/update-notifier.desktop"
MINUTEURS="apt-daily.timer apt-daily-upgrade.timer unattended-upgrades.service"

# Depuis SSH, gsettings et gio ne trouvent pas la session du bureau sans ca.
export DBUS_SESSION_BUS_ADDRESS="${DBUS_SESSION_BUS_ADDRESS:-unix:path=/run/user/$(id -u)/bus}"

if [ "$(id -u)" = 0 ]; then
    echo "a lancer sans sudo (il le demandera lui-meme)" >&2
    exit 1
fi

if [ "${1:-}" = "--reactiver-maj" ]; then
    printf 'APT::Periodic::Update-Package-Lists "1";\nAPT::Periodic::Unattended-Upgrade "1";\n' \
        | sudo tee "$AUTO_MAJ" >/dev/null
    sudo systemctl enable --now $MINUTEURS
    rm -f "$NOTIF"
    sudo snap refresh --unhold >/dev/null 2>&1 || true
    echo "mises a jour automatiques reactivees (reglages d'origine d'Ubuntu)"
    exit 0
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

echo "== mises a jour automatiques"
printf 'APT::Periodic::Update-Package-Lists "0";\nAPT::Periodic::Unattended-Upgrade "0";\n' \
    | sudo tee "$AUTO_MAJ" >/dev/null
sudo systemctl disable --now $MINUTEURS >/dev/null 2>&1 || true
# La fenetre "Logiciels a mettre a jour" : masquee pour cet utilisateur.
mkdir -p "$(dirname "$NOTIF")"
printf '[Desktop Entry]\nType=Application\nName=update-notifier\nHidden=true\n' > "$NOTIF"
# Les snaps (Firefox, Mesa) se mettent a jour en arriere-plan : en attente
# sans limite. Le simulateur n'en depend plus, mais une mise a jour pendant
# la demo prendrait du processeur.
sudo snap refresh --hold >/dev/null 2>&1 || true
for m in $MINUTEURS; do
    # is-enabled repond "disabled" ET sort en erreur pour un service coupe :
    # on garde sa reponse, sans rien y ajouter.
    etat="$(systemctl is-enabled "$m" 2>/dev/null)" || true
    printf '   %-30s %s\n' "$m" "${etat:-?}"
done
echo "   coupees (--reactiver-maj pour revenir aux reglages d'Ubuntu)"

echo "fait. Double-clic sur l'icone Bras robot du bureau."
