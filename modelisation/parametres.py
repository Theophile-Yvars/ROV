# -*- coding: utf-8 -*-
"""
Paramètres centraux du ROV : SOURCE UNIQUE des dimensions.

Ne pas modifier parametres.FCStd à la main : il est régénéré à partir de ce
fichier par scripts/sync_parametres.py (via le pont ou freecadcmd).

Format de chaque ligne : (alias, valeur, commentaire)
  - alias      : nom utilisable dans FreeCAD -> parametres#Params.<alias>
  - valeur     : "80 mm", "1025 kg/m^3"... ou une expression "=a + b"
  - commentaire: d'où vient la valeur. [relevé] = mesuré dans tes pièces
                 existantes ; [à confirmer] = estimation à vérifier.
"""

GROUPES = [
    ("Tube étanche (cabin acrylique, dôme hémisphérique, usage faible profondeur)", [
        ("tube_d_int",    "80 mm",  "Diamètre intérieur [confirmé]"),
        ("tube_d_ext",    "90 mm",  "Diamètre extérieur [confirmé]"),
        ("tube_paroi",    "=(tube_d_ext - tube_d_int) / 2", "Épaisseur de paroi (5 mm)"),
        ("tube_longueur", "240 mm", "Longueur du tube seul, sans le dôme [confirmé]"),
        ("longueur_utile", "=tube_longueur - bouchon_intrusion", "Longueur disponible pour l'électronique : rien dans le dôme [confirmé]"),
        ("dome_r_ext",    "=tube_d_ext / 2", "Rayon extérieur du dôme hémisphérique [à confirmer : supposé = rayon du tube]"),
    ]),

    ("Bouchon arrière (plaque vissée + joint caoutchouc)", [
        ("bouchon_zone_d",     "=tube_d_int", "Zone utilisable de la plaque pour les traversées : Ø80, vis de fermeture à l'extérieur [confirmé]"),
        ("bouchon_d",          "110 mm", "Diamètre total de la plaque acrylique [à confirmer]"),
        ("bouchon_ep",         "10 mm",  "Épaisseur de la plaque [à confirmer]"),
        ("bride_ep",           "10 mm",  "Épaisseur de la bride collée sur le tube [à confirmer]"),
        ("bouchon_intrusion",  "0 mm",   "Profondeur d'entrée du bouchon dans le tube [à confirmer : 0 si plaque à plat]"),
        ("bouchon_nb_vis",     "6",      "Nombre de vis de la plaque [à confirmer]"),
        ("bouchon_entraxe_vis","98 mm",  "Diamètre du cercle de perçage des vis [à confirmer]"),
    ]),

    ("Supports internes (anneaux)", [
        ("jeu_radial",      "0.25 mm", "Jeu entre anneau et tube, par côté [relevé : Ø79.5 dans Ø80]"),
        ("anneau_d_ext",    "=tube_d_int - 2 * jeu_radial", "Diamètre extérieur des anneaux (79.5 mm)"),
        ("anneau_paroi",    "2 mm",   "Épaisseur radiale des anneaux [relevé]"),
        ("anneau_d_int",    "=anneau_d_ext - 2 * anneau_paroi", "Diamètre intérieur des anneaux (75.5 mm)"),
        ("anneau_largeur",  "10 mm",  "Largeur (axiale) d'un anneau [relevé]"),
        ("plateau_ep",      "2 mm",   "Épaisseur des plateaux internes [relevé]"),
        ("plateau_largeur", "60 mm",  "Largeur du plateau électronique [relevé]"),
    ]),

    ("Tige de guidage commune", [
        ("tige_d",          "5 mm",  "Diamètre du perçage de la tige [relevé]"),
        ("tige_bossage_d",  "8 mm",  "Diamètre du bossage autour de la tige [relevé]"),
        ("tige_excentre",   "35 mm", "Distance axe du tube -> axe de la tige (vers le bas) [relevé]"),
    ]),

    ("Raspberry Pi 5 (8 Go)", [
        ("pi_longueur",     "85 mm",  "Longueur de la carte [confirmé : Pi 5]"),
        ("pi_largeur",      "56 mm",  "Largeur de la carte [confirmé : Pi 5]"),
        ("pi_hauteur",      "20 mm",  "Hauteur totale avec Active Cooler, dessous du circuit -> point le plus haut [mesuré]"),
        ("pi_masse",        "47 g",   "Masse sans refroidisseur [à confirmer]"),
        ("pi_cooler_h",     "0 mm",   "Dépassement supplémentaire de l'Active Cooler (déjà inclus dans pi_hauteur) [mesuré]"),
        ("pi_trou_bord",    "3.5 mm", "Distance trous -> petit bord côté opposé aux ports [standard Pi]"),
        ("pi_vis_auto_d",   "2.2 mm", "Avant-trou pour vis M2.5 autotaraudeuse (fixation dans le plateau)"),
        ("pi_trous_x",      "49 mm",  "Entraxe des trous de fixation, petit côté [relevé, standard Pi]"),
        ("pi_trous_y",      "58 mm",  "Entraxe des trous de fixation, grand côté [relevé, standard Pi]"),
        ("pi_entretoise_d", "5 mm",   "Diamètre des entretoises [relevé]"),
        ("pi_vis_d",        "3 mm",   "Perçage des entretoises (vis M2.5) [relevé]"),
    ]),

    ("Propulseurs (AliExpress 4001253448334)", [
        ("nb_propulseurs",  "4",      "Nombre de propulseurs [confirmé]"),
        ("moteur_d",        "32 mm",  "Diamètre extérieur du propulseur (tuyère) [à confirmer : anneaux Ø32 de support-core]"),
        ("moteur_longueur", "60 mm",  "Longueur totale du propulseur [à confirmer]"),
        ("moteur_masse",    "100 g",  "Masse dans l'air d'un propulseur [à confirmer]"),
    ]),

    ("Batterie Zeee LiPo 3S 11.1V 7200mAh 80C, prise EC5 (Amazon)", [
        ("batt_longueur",   "138 mm", "Longueur [mesuré]"),
        ("batt_largeur",    "46 mm",  "Largeur [mesuré]"),
        ("batt_hauteur",    "36 mm",  "Hauteur [mesuré]"),
        ("batt_masse",      "471 g",  "Masse avec câbles et prise (±15 g) [confirmé : fiche]"),
        ("batt_tension",    "11.1 V", "Tension nominale 3S [confirmé]"),
        ("batt_capacite",   "7.2 A*h", "Capacité [confirmé]"),
    ]),

    ("Caméra Raspberry Pi Camera Module 3 Wide (SC0874)", [
        ("cam_longueur",   "25 mm",   "Largeur de la carte [doc. officielle Raspberry Pi, à vérifier]"),
        ("cam_largeur",    "24 mm",   "Hauteur de la carte [doc. officielle, à vérifier]"),
        ("cam_hauteur",    "12.4 mm", "Épaisseur totale avec objectif Wide [doc. officielle, à vérifier]"),
        ("cam_trous_x",    "21 mm",   "Entraxe des trous de fixation, grand côté [doc. officielle, à vérifier]"),
        ("cam_trous_y",    "12.5 mm", "Entraxe des trous de fixation, petit côté [doc. officielle, à vérifier]"),
        ("cam_vis_d",      "2.2 mm",  "Diamètre des trous (vis M2) [doc. officielle, à vérifier]"),
        ("cam_fov_diag",   "120 deg", "Champ de vision diagonal (Wide) [doc. officielle]"),
        ("cam_masse",      "10 g",    "Masse [confirmé : fiche Amazon]"),
        ("cam_objectif_dz", "0 mm",   "Décalage vertical centre objectif - centre des 4 trous [à mesurer]"),
        ("cam_entretoise_h", "2.5 mm", "Hauteur des entretoises derrière la carte caméra (composants + connecteur)"),
        ("cam_vis_auto_d", "1.8 mm",  "Avant-trou pour vis M2 autotaraudeuse"),
        ("cam_support_ep", "3 mm",    "Épaisseur du support caméra"),
    ]),

    ("UBEC FEICHAO 8A, entrée 7-25.5V, sortie 5/6V (Amazon)", [
        ("ubec_longueur",   "65 mm", "Longueur [mesuré]"),
        ("ubec_largeur",    "23 mm", "Largeur [mesuré]"),
        ("ubec_hauteur",    "10 mm", "Hauteur [mesuré]"),
        ("ubec_masse",      "41 g",  "Masse [confirmé : fiche]"),
    ]),

    ("ESC DollaTek 60A bidirectionnel 2-6S, UBEC 5V 5A (Amazon)", [
        ("nb_esc",          "=nb_propulseurs", "Un ESC par propulseur [confirmé : 4]"),
        ("esc_masse",       "60 g",   "Masse d'un ESC [confirmé : fiche Amazon]"),
        ("esc_longueur",    "80 mm",  "Longueur hors câbles [confirmé]"),
        ("esc_largeur",     "40 mm",  "Largeur [confirmé]"),
        ("esc_hauteur",     "15 mm",  "Épaisseur [confirmé]"),
        ("esc_enrobage_ep", "3 mm",   "Épaisseur de résine autour de chaque ESC, montés HORS du tube près des propulseurs [décidé]"),
    ]),

    ("Capteur de pression MS5837 10 m, boîtier 316L filetage M10 (AliExpress 1005009921154114)", [
        ("capteur_filetage_d", "10 mm",  "Filetage M10 : se monte dans un trou de 10 mm du bouchon, comme une traversée [confirmé]"),
        ("capteur_six_pans",   "14 mm",  "Six pans de l'écrou / du corps [à mesurer]"),
        ("capteur_longueur_int", "25 mm", "Longueur qui dépasse à l'intérieur du bouchon, hors câble [à mesurer]"),
        ("capteur_longueur_ext", "15 mm", "Longueur qui dépasse à l'extérieur du bouchon [à mesurer]"),
    ]),

    ("Traversées du bouchon arrière", [
        ("trav_trou_d",      "10 mm", "Perçage d'une traversée WetLink / capteur M10 [à confirmer selon modèle WetLink]"),
        ("trav_entraxe_min", "20 mm", "Entraxe minimal entre deux traversées (place pour l'écrou et la clé) [à confirmer]"),
        ("trav_encombrement_d", "18 mm", "Diamètre de l'écrou intérieur d'une traversée [à confirmer]"),
        ("trav_longueur_int", "15 mm", "Longueur qui dépasse à l'intérieur du bouchon [à confirmer]"),
        ("nb_traversees",    "6",     "RJ45 (ombilical), capteur pression, alim ESC, signaux ESC, alim lampe, purge [confirmé]"),
    ]),
    ("Module d'alimentation Pixhawk (Amazon B0BCJM3R5P) : tension + courant batterie", [
        ("alim_longueur",  "30 mm", "Longueur du circuit, sorties XT60 en queue de cochon en plus [à confirmer : format courant ~25 x 21]"),
        ("alim_largeur",   "25 mm", "Largeur du circuit [à confirmer]"),
        ("alim_hauteur",   "10 mm", "Hauteur avec composants [à confirmer : format courant ~9]"),
        ("alim_trous_x",   "0 mm",  "Entraxe des trous de fixation, si présents [à confirmer]"),
        ("alim_trous_y",   "0 mm",  "Entraxe des trous de fixation, si présents [à confirmer]"),
    ]),

    ("Convertisseur analogique ADS1115 (AliExpress 1005009093528022)", [
        ("adc_longueur",   "28 mm",  "Longueur du circuit, côté barrette 10 broches [à confirmer : format courant 28 x 17.8]"),
        ("adc_largeur",    "17.8 mm", "Largeur du circuit [à confirmer]"),
        ("adc_hauteur",    "11 mm",  "Hauteur avec barrette de broches soudée [à confirmer]"),
        ("adc_trou_d",     "2.5 mm", "Diamètre des trous de fixation, s'il y en a [à confirmer]"),
    ]),

    ("Plaque de distribution XT60 (Amazon B0GV35V79B) : HORS du tube, enrobée de résine", [
        ("distrib_longueur", "69 mm", "Longueur de la carte, XT60 mâle d'entrée comprise [mesuré ; fiche Amazon fausse]"),
        ("distrib_largeur",  "25 mm", "Largeur de la carte [mesuré]"),
        ("distrib_hauteur",  "19 mm", "Carte + XT60 femelles, sans fiche [mesuré]"),
        ("distrib_h_fiches", "40 mm", "Hauteur avec les fiches XT60 branchées [mesuré : au moins 40]"),
        ("distrib_trous_x",  "20 mm", "Entraxe des trous dans la largeur [mesuré]"),
        ("distrib_trous_y",  "35 mm", "Entraxe des trous dans la longueur [mesuré]"),
        ("distrib_enrobage_ep", "3 mm", "Épaisseur de résine autour de la carte (fils soudés, sans fiches)"),
    ]),

    ("Embranchement intérieur (batterie -> traversée ESC, UBEC, lampe)", [
        ("embr_longueur", "40 mm", "Zone réservée : doubleur XT60 ou 2 Wago 221 [à confirmer]"),
        ("embr_largeur",  "23 mm", "Zone réservée [à confirmer]"),
        ("embr_hauteur",  "20 mm", "Zone réservée [à confirmer]"),
        ("nb_sorties_int", "3",    "Traversée alim ESC, UBEC, lampe"),
    ]),

    ("Capteur de température intérieure TMP102 (I2C, 3.3 V)", [
        ("tmp_longueur", "15 mm", "Carte [confirmé : fiche]"),
        ("tmp_largeur",  "15 mm", "Carte [confirmé : fiche]"),
        ("tmp_hauteur",  "4 mm",  "Hauteur sans broches [à confirmer]"),
        ("tmp_fenetre",  "10 mm", "Fenêtre dans le plateau sous le capteur (au plus près de la batterie)"),
    ]),

    ("Centrale inertielle BNO055 (GY-BNO055, Amazon B0C39ZRPZ8)", [
        ("imu_longueur", "27 mm", "Longueur de la carte [à confirmer]"),
        ("imu_largeur",  "20 mm", "Largeur de la carte [à confirmer]"),
        ("imu_hauteur",  "12 mm", "Hauteur avec barrette de broches [à confirmer]"),
    ]),

    ("Fixation extérieure (support-core)", [
        ("collier_tube_d",  "=tube_d_ext", "Diamètre intérieur du collier sur le tube [relevé : 89]"),
        ("collier_paroi",   "2 mm",   "Épaisseur radiale des colliers [relevé]"),
        ("collier_ep",      "4 mm",   "Épaisseur des pièces de fixation [relevé]"),
    ]),

    ("Berceau intérieur (2 modules PLA)", [
        ("berceau_cadre_ep",   "6 mm",   "Épaisseur (selon l'axe) des cadres du berceau"),
        ("berceau_rail_ep",    "2.5 mm", "Épaisseur des rails latéraux de la batterie"),
        ("berceau_rail_z_bas", "=-28 mm", "Bas des rails (z, axe du tube = 0) : limité par la paroi"),
        ("berceau_jeu_batt",   "0.5 mm", "Jeu latéral entre batterie et rails"),
        ("berceau_y_debut",    "15 mm",  "Début du berceau côté bouchon (y) : 0-15 mm réservé aux traversées"),
        ("berceau_y_batt",     "25 mm",  "Face arrière de la batterie (y) : cadre arrière de 10 mm"),
        ("batt_fils_l",        "120 mm", "Longueur des fils de la batterie jusqu'à l'EC5, sortie côté bouchon [mesuré]"),
        ("batt_fils_cote",     "-1",     "Côté de sortie des fils batterie, vu vers le dôme : -1 = gauche, 1 = droite"),
        ("fix_bouchon_x",      "28 mm",  "Goujons collés sur le bouchon : x = +/- cette valeur"),
        ("fix_bouchon_z",      "=-15 mm", "Goujons collés sur le bouchon : hauteur z"),
        ("goujon_tete_h",      "3 mm",   "Hauteur de la tête de la vis M3 x 30 collée (tête cylindrique)"),
        ("goujon_rondelle_d",  "12 mm",  "Rondelle large collée sous la tête (surface de collage)"),
        ("goujon_rondelle_ep", "0.8 mm", "Épaisseur de la rondelle"),
        ("lamage_ecrou_d",     "11 mm",  "Lamage rond pour serrer l'écrou M3 à la douille de 5.5"),
        ("vis_d",              "3.4 mm", "Perçage de passage vis M3"),
        ("ecrou_plats",        "5.7 mm", "Écrou M3 sur plats + jeu (logement hexagonal)"),
        ("ecrou_ep",           "3 mm",   "Profondeur du logement d'écrou"),
        ("collier_fente_l",    "4 mm",   "Fente pour collier de serrage : longueur"),
        ("collier_fente_w",    "2 mm",   "Fente pour collier de serrage : largeur"),
    ]),

    ("Impression 3D", [
        ("jeu_ajustement",  "0.2 mm", "Jeu pour un ajustement glissant entre deux pièces imprimées"),
        ("paroi_min",       "1.6 mm", "Paroi minimale imprimable (4 passes de 0.4 mm)"),
        ("impr_x",          "220 mm", "Plateau d'impression X : Anet A8 [confirmé]"),
        ("impr_y",          "220 mm", "Plateau d'impression Y : Anet A8 [confirmé]"),
        ("impr_z",          "240 mm", "Hauteur d'impression max : Anet A8 [confirmé]"),
    ]),

    ("Physique", [
        ("rho_eau",         "1000 kg/m^3", "Eau douce : usage principal, base de l'équilibrage [confirmé]"),
        ("rho_eau_mer",     "1025 kg/m^3", "Eau salée : usage occasionnel, à compenser par du lest ajouté [confirmé]"),
        ("profondeur_max",  "10 m",        "Profondeur de service visée [à confirmer]"),
    ]),
]
