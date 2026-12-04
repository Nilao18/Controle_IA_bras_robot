#!/bin/bash
# Configure la UNO Q pour qu'elle demarre directement sur le bureau XFCE,
# ecran toujours allume, sans mot de passe ni verrouillage.
#
#   sudo ~/installer_bureau.sh            installe
#   sudo ~/installer_bureau.sh --retirer  remet la configuration d'origine
#
# Puis redemarrer proprement : sudo reboot
#
# Ce qui est touche, et rien d'autre :
#   /etc/lightdm/lightdm.conf.d/50-demo-autologin.conf   ouverture automatique
#   ~/.config/autostart/<verrou>.desktop                 verrou d'ecran desactive
#   ~/.config/autostart/demo-ecran.desktop               ecran jamais eteint
#   ~/.local/bin/demo-ecran.sh                           (lance par le precedent)
#
# RACINE permet de tester le script dans un dossier vide :
#   RACINE=/tmp/essai UTILISATEUR=arduino ./installer_bureau.sh

set -euo pipefail

RACINE="${RACINE:-}"
UTILISATEUR="${UTILISATEUR:-${SUDO_USER:-arduino}}"
SESSION="xfce"                       # /usr/share/xsessions/xfce.desktop
MAISON="$RACINE/home/$UTILISATEUR"
[ -z "$RACINE" ] && MAISON="$(getent passwd "$UTILISATEUR" | cut -d: -f6)"

CONF_LIGHTDM="$RACINE/etc/lightdm/lightdm.conf.d/50-demo-autologin.conf"
AUTOSTART="$MAISON/.config/autostart"
SCRIPT_ECRAN="$MAISON/.local/bin/demo-ecran.sh"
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
    rm -fv "$CONF_LIGHTDM" "$AUTOSTART/demo-ecran.desktop" "$SCRIPT_ECRAN"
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

proprietaire "$MAISON/.config" "$AUTOSTART" "$AUTOSTART"/*.desktop \
             "$MAISON/.local" "$MAISON/.local/bin" "$SCRIPT_ECRAN"
echo
echo "fait. Redemarrer proprement pour appliquer : sudo reboot"
