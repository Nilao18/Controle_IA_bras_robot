"""Les 29 familles du trieur (demo B), une reference Wurth par famille.

Commande du 4 decembre 2026, 3 pieces de chaque. L'ordre est celui de la
liste de Quentin ; `dossier` nomme le sous-dossier du jeu d'images et ne doit
plus changer une fois des images collectees.
"""

from collections import namedtuple

Famille = namedtuple("Famille", "dossier court serie reference")

FAMILLES = (
    Famille("mlcc",             "MLCC",       "WCAP-CSGP",     "885012210031"),
    Famille("elec_cms",         "ELEC CMS",   "WCAP-ASLI",     "865080253011"),
    Famille("elec_tht",         "ELEC THT",   "WCAP-ATG5",     "860020375017"),
    Famille("film",             "FILM",       "WCAP-FTBP",     "890303326003CS"),
    Famille("star_tec",         "STAR-TEC",   "WE-STAR-TEC",   "74271142"),
    Famille("ferrite_pcb",      "MPSB",       "WE-MPSB",       "74279226101"),
    Famille("mode_commun_power", "CMBNC",     "WE-CMBNC",      "7448013501"),
    Famille("mode_commun_data", "CNSW",       "WE-CNSW",       "744235900"),
    Famille("self_blindee",     "WE-PD",      "WE-PD",         "7447709100"),
    Famille("self_ouverte",     "WE-TI",      "WE-TI",         "7447480471"),
    Famille("quartz",           "QUARTZ",     "WE-XTAL",       "830003179B"),
    Famille("afficheur_7seg",   "7 SEG",      "WL-S7DS",       "157143S12800"),
    Famille("led_5mm",          "LED 5MM",    "WL-TMRC",       "151051VS04000"),
    Famille("step_down",        "FDSM",       "MagI3C-FDSM",   "173010535"),
    Famille("bornier",          "BORNIER",    "WR-TBL",        "691137710002"),
    Famille("sma",              "SMA",        "WR-SMA",        "60312002114503"),
    Famille("usb",              "USB",        "WR-USB",        "614004134726"),
    Famille("jack_dc",          "JACK DC",    "WR-DC",         "694106301002"),
    Famille("m12",              "M12",        "WR-CIRCM",      "643250100304"),
    Famille("wire_to_board",    "MPC4",       "WR-MPC4",       "649004227222"),
    Famille("toggle",           "TOGGLE",     "WS-TOTV",       "472121020421"),
    Famille("dip",              "DIP",        "WS-DITV",       "418117270908"),
    Famille("tact",             "TACT",       "WS-TATV",       "430456043736"),
    Famille("lever",            "LEVER",      "WS-MITV",       "463092393403"),
    Famille("spacer",           "SPACER",     "WA-SMSE",       "9771060360R"),
    Famille("redcube",          "REDCUBE",    "WP-PLUG",       "7464000"),
    Famille("dissipateur",      "DISSIP.",    "WE-HIC",        "40905110092424"),
    Famille("interface_therm",  "TGFG",       "WE-TGFG",       "407150015050"),
    Famille("support_pile",     "PILE",       "WA-BCPH",       "79548211"),
)

assert len(FAMILLES) == 29
assert len({f.dossier for f in FAMILLES}) == 29
