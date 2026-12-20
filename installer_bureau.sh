#!/bin/bash
# Configure la UNO Q pour qu'elle demarre directement sur le bureau XFCE,
# en portrait, ecran toujours allume, sans mot de passe ni verrouillage.
#
#   sudo ~/installer_bureau.sh            installe
#   sudo ~/installer_bureau.sh --retirer  remet la configuration d'origine
#   sudo ROTATION=right ~/installer_bureau.sh   autre sens de rotation
#   (left : le bord gauche de l'ecran devient le haut ; normal : paysage)
#
# Puis redemarrer proprement : sudo reboot
#
# Ce qui est touche, et rien d'autre :
#   /etc/lightdm/lightdm.conf.d/50-demo-autologin.conf   ouverture automatique
#   ~/.config/autostart/<verrou>.desktop                 verrou d'ecran desactive
#   ~/.config/autostart/demo-ecran.desktop               ecran jamais eteint
#   ~/.local/bin/demo-ecran.sh                           (lance par le precedent)
#   /etc/lightdm/lightdm.conf.d/51-demo-rotation.conf    portrait des le demarrage
#   /usr/local/bin/demo-rotation.sh                      (lance par le precedent)
#   ~/Desktop/demo-*.desktop                             icones des demos
#
# RACINE permet de tester le script dans un dossier vide :
#   RACINE=/tmp/essai UTILISATEUR=arduino ./installer_bureau.sh

set -euo pipefail

RACINE="${RACINE:-}"
UTILISATEUR="${UTILISATEUR:-${SUDO_USER:-arduino}}"
SESSION="xfce"                       # /usr/share/xsessions/xfce.desktop
ROTATION="${ROTATION:-left}"          # valide sur l'ecran le 4/12/2026
case "$ROTATION" in normal|left|right|inverted) ;;
    *) echo "ROTATION : normal, left, right ou inverted" >&2; exit 1 ;; esac
MAISON="$RACINE/home/$UTILISATEUR"
[ -z "$RACINE" ] && MAISON="$(getent passwd "$UTILISATEUR" | cut -d: -f6)"

CONF_LIGHTDM="$RACINE/etc/lightdm/lightdm.conf.d/50-demo-autologin.conf"
AUTOSTART="$MAISON/.config/autostart"
SCRIPT_ECRAN="$MAISON/.local/bin/demo-ecran.sh"
CONF_ROTATION="$RACINE/etc/lightdm/lightdm.conf.d/51-demo-rotation.conf"
SCRIPT_ROTATION="$RACINE/usr/local/bin/demo-rotation.sh"
BUREAU="$MAISON/Desktop"
PYTHON="$MAISON/hand_env/bin/python3"
# Les deux verrous possibles sous XFCE. On ne desactive que ceux qui existent.
VERROUS="light-locker xfce4-screensaver"

if [ -z "$RACINE" ] && [ "$(id -u)" -ne 0 ]; then
    echo "a lancer avec sudo : sudo $0 $*" >&2
    exit 1
fi

proprietaire() {   # ce que le script cree dans le dossier personnel revient a l'utilisateur
    if [ -z "$RACINE" ]; then chown "$UTILISATEUR:$UTILISATEUR" "$@"; fi
}

if [ "${1:-}" = "--retirer" ]; then
    rm -fv "$CONF_LIGHTDM" "$AUTOSTART/demo-ecran.desktop" "$SCRIPT_ECRAN" \
           "$CONF_ROTATION" "$SCRIPT_ROTATION" "$BUREAU"/demo-*.desktop
    for v in $VERROUS; do rm -fv "$AUTOSTART/$v.desktop"; done
    echo "configuration d'origine remise. sudo reboot pour l'appliquer."
    exit 0
fi

# 1. Ouverture de session automatique ------------------------------------
mkdir -p "$(dirname "$CONF_LIGHTDM")"
cat > "$CONF_LIGHTDM" <<EOF
# Ecrit par installer_bureau.sh (demonstrateur IA embarquee).
# Supprimer ce fichier pour retrouver l'ecran de connexion.
[Seat:*]
autologin-user=$UTILISATEUR
autologin-user-timeout=0
autologin-session=$SESSION
EOF
echo "ouverture automatique : $CONF_LIGHTDM"

# 1 bis. Portrait ------------------------------------------------------------
# LightDM lance display-setup-script des que le serveur X demarre, avant meme
# l'ouverture de session : l'ecran est en portrait du debut a la fin.
# Il ne doit JAMAIS echouer : un echec empecherait LightDM de demarrer.
mkdir -p "$(dirname "$SCRIPT_ROTATION")"
cat > "$SCRIPT_ROTATION" <<EOF
#!/bin/sh
# Ecrit par installer_bureau.sh. Oriente la premiere sortie video branchee.
SORTIE=\$(xrandr --query 2>/dev/null | awk '/ connected/{print \$1; exit}')
[ -n "\$SORTIE" ] && xrandr --output "\$SORTIE" --rotate $ROTATION 2>/dev/null
exit 0
EOF
chmod 755 "$SCRIPT_ROTATION"
cat > "$CONF_ROTATION" <<EOF
# Ecrit par installer_bureau.sh. Supprimer pour revenir au paysage.
[Seat:*]
display-setup-script=/usr/local/bin/demo-rotation.sh
EOF
echo "rotation $ROTATION : $CONF_ROTATION"

# 2. Pas de verrouillage ---------------------------------------------------
# Un fichier du meme nom dans ~/.config/autostart, avec Hidden=true, masque
# celui du systeme pour cet utilisateur seulement.
mkdir -p "$AUTOSTART"
for v in $VERROUS; do
    if [ -e "$RACINE/etc/xdg/autostart/$v.desktop" ]; then
        printf '[Desktop Entry]\nType=Application\nName=%s\nHidden=true\n' "$v" \
            > "$AUTOSTART/$v.desktop"
        echo "verrou desactive : $v"
    fi
done

# 3. Ecran jamais eteint -----------------------------------------------------
# Execute a chaque ouverture de session : ces reglages vivent dans la session
# graphique, pas dans un fichier systeme.
mkdir -p "$(dirname "$SCRIPT_ECRAN")"
cat > "$SCRIPT_ECRAN" <<'EOF'
#!/bin/sh
# Ecran de demonstration : ni economiseur, ni mise en veille, ni verrou.
xset s off s noblank -dpms
# icones du bureau marquees comme sures (sinon XFCE demande confirmation)
for f in "$HOME"/Desktop/demo-*.desktop; do
    [ -e "$f" ] || continue
    command -v gio >/dev/null && gio set -t string "$f" \
        metadata::xfce-exe-checksum "$(sha256sum "$f" | cut -d' ' -f1)" 2>/dev/null
done
# reappliquee a l'ouverture de session, au cas ou XFCE remettrait un profil d'ecran
[ -x /usr/local/bin/demo-rotation.sh ] && /usr/local/bin/demo-rotation.sh
if command -v xfconf-query >/dev/null; then
    pm="xfconf-query -c xfce4-power-manager -n -p /xfce4-power-manager"
    $pm/dpms-enabled                  -t bool -s false 2>/dev/null || true
    $pm/blank-on-ac                   -t int  -s 0     2>/dev/null || true
    $pm/lock-screen-suspend-hibernate -t bool -s false 2>/dev/null || true
    xfconf-query -c xfce4-session -n -p /shutdown/LockScreen -t bool -s false 2>/dev/null || true
fi
EOF
chmod +x "$SCRIPT_ECRAN"
cat > "$AUTOSTART/demo-ecran.desktop" <<EOF
[Desktop Entry]
Type=Application
Name=Ecran de demonstration toujours allume
Exec=$SCRIPT_ECRAN
EOF
echo "ecran toujours allume : $SCRIPT_ECRAN"

# 4. Icones du bureau --------------------------------------------------------
# XFCE refuse de lancer une icone qu'il n'a pas vue marquee comme sure : le
# script de session (demo-ecran.sh) la marque a chaque ouverture.
icone() {   # icone <fichier> <nom> <description> <image> <programme.py> [args]
    cat > "$BUREAU/$1.desktop" <<EOF
[Desktop Entry]
Type=Application
Name=$2
Comment=$3
Icon=$4
Exec=$PYTHON $MAISON/$5 ${6:-}
Path=$MAISON
Terminal=false
EOF
    chmod 755 "$BUREAU/$1.desktop"
    echo "icone : $BUREAU/$1.desktop"
}
mkdir -p "$BUREAU"

# Les deux icones de demonstration passent par bras_lanceur.py : il pose
# les questions (simulateur sur HDMI ou non, servos, page web) puis lance
# ce qu'il faut. Une icone n'a pas de terminal, donc pas de place pour des
# options en ligne de commande, et il faut bien les choisir quelque part.
icone demo-bras "Bras robot" \
      "Pilotage du bras par la main — ecran de lancement" \
      applications-engineering bras_lanceur.py
icone demo-trieur "Trieur de composants" \
      "Reconnaissance des 29 familles Wurth et des cartes" \
      edit-find bras_lanceur.py --trieur

icone demo-mise-au-point "Mise au point" \
      "Retour camera pour regler la nettete de l'objectif" camera-photo mise_au_point.py
icone demo-collecte-trieur "Collecte trieur" \
      "Images d'entrainement du trieur de composants" applets-screenshooter collecte_trieur.py

proprietaire "$BUREAU"/demo-*.desktop
proprietaire "$MAISON/.config" "$AUTOSTART" "$AUTOSTART"/*.desktop \
             "$MAISON/.local" "$MAISON/.local/bin" "$SCRIPT_ECRAN"
echo
echo "fait. Redemarrer proprement pour appliquer : sudo reboot"
