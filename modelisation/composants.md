# Inventaire des composants à modéliser

À remplir au pied à coulisse (en mm et en g). Laisser vide ce qui ne s'applique pas.
Une fois rempli, les valeurs sont reportées dans [`parametres.py`](parametres.py).

**Fixation** : nombre de trous, entraxe, taille de vis (ex. « 2 trous, 20 mm, M3 »).
**Placement** : « tube » (dans le tube étanche) ou « ext » (sur le châssis, dans l'eau).

| # | Composant | Qté | Lien | Nature exacte | L × l × h (ou Ø × L) | Masse | Fixation | Placement |
|---|---|---|---|---|---|---|---|---|
| 1 | Tube étanche acrylique | 1 | AliExpress (cabin) | Tube Ø90/80, dôme hémisphérique | Ø90 × 240 (sans dôme) | | | – |
| 2 | Bouchon arrière | 1 | (avec le tube) | Plaque vissée + joint caoutchouc | Ø ? × ép. ? | | ? vis sur Ø ? | – |
| 3 | Propulseur | 4 | AliExpress 4001253448334 | | | | | ext |
| 4 | Capteur de pression MS5837, version 10 m, 316L | 1 | AliExpress 1005009921154114 | Pression + température, I2C | ? (six pans / longueurs à mesurer) | | Filetage M10 (trou 10 mm) | bouchon |
| 5 | Module d'alimentation Pixhawk (tension + courant batterie) | 1 | Amazon B0BCJM3R5P (aussi AliExpress 1005011561105241) | Entrée/sortie XT60, sorties analogiques -> ADS1115. Vérifier le courant max (souvent 30 A en continu) | ~25 × 21 × 9 + câbles (à mesurer) | | | tube, arrière gauche |
| 6 | Convertisseur ADS1115 | 1 | AliExpress 1005009093528022 | Carte CAN 4 voies | ~28 × 17.8 × 11 | | | tube |
| 7 | Capteur de température TMP102 (température intérieure) | 1 | atelierdelarobotique.fr (aussi AliExpress 1005009939300953) | I2C, 1.4-3.6 V (3.3 V de la Pi), ±0.5 °C, adresse 0x48 par défaut | 15 × 15 | 10 g | | tube, sur le plateau au-dessus de la batterie |
| 8 | ? | 1 | Amazon B089YP18HY | | | | | |
| 9 | ESC DollaTek 60A bidirectionnel (2-6S, UBEC 5V 5A) | 4 | Amazon B09W9K1YZ1 (à confirmer) | Variateur brushless, marche arrière directe, à souder | 80 × 40 × 15 | 60 g | | ext, noyé dans la résine près du propulseur (tester avant d'enrober, prévoir 1 de rechange) |
| 10 | ? | 1 | Amazon B07DD9L6P6 | | | | | |
| 11 | Plaque de distribution XT60 (1 entrée, 4 sorties) + doubleur | 1 | Amazon B0GV35V79B | Fiche Amazon fausse (indique 53 × 33 × 20) | 69 × 25 × 19, 40 avec fiches branchées | | 4 trous, 20 × 35 | ext, fils soudés sans fiches et noyée dans la résine près des ESC |
| 12 | Raspberry Pi 5 (8 Go) | 1 | | Pi 5 + refroidisseur actif ? | 85 × 56 × ? (hauteur des ports à mesurer) | ~47 g | 4 × M2.5, 49 × 58 | tube |
| 13 | Raspberry Pi Camera Module 3 Wide (SC0874) | 1 | Amazon | CMOS 12 MP, autofocus, 120° diag. | 25 × 24 × 12.4 (doc. officielle) | 10 g | 4 × M2, 21 × 12.5 | tube, objectif au centre du dôme |
| 14 | Lampe | ? | AliExpress (lampe) | | | | | ext |
| 15 | Centrale inertielle BNO055 (GY-BNO055, 9 axes) | 1 | Amazon B0C39ZRPZ8 | I2C, orientation absolue | ~27 × 20 × 12 (à mesurer) | | | tube, sous la Pi, loin des câbles de puissance |
| 16 | Traversées WetLink (Blue Robotics) | 5 ? | bluerobotics.com | RJ45 ombilical, alim ESC, signaux ESC, alim lampe (+ capteur M10 à part) | | | Perçage 10 mm ? | bouchon |
| 20 | Bouchon de purge (vent plug M10) | 1 | à prévoir | Test de vide avant plongée + sécurité LiPo | | | Perçage 10 mm | bouchon |
| 17 | Batterie Zeee LiPo 3S 7200 mAh 80C | 1 | Amazon | 11.1 V, prise EC5, équilibrage JST-XH | 138 × 46 × 36 (±2) | 471 g | | tube |
| 19 | UBEC FEICHAO 8A (5/6 V, entrée 7-25.5 V) | 1 | Amazon (B089YP18HY ou B07DD9L6P6 ?) | Régulateur 5 V pour la Pi et l'électronique | 65 × 23 × 10 | 41 g | | tube |
| 18 | Distribution « connecteur de puissance » | 1 | AliExpress 1005010193022875 | Rôle à préciser (pas la plaque de distribution) | | | | |
