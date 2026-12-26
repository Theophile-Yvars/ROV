# -*- coding: utf-8 -*-
"""
Géométrie commune aux deux modules du berceau (arrière : batterie, avant : Pi + caméra).

Repère : axe du tube = Y (y = 0 côté bouchon, y = tube_longueur au plan du dôme),
Z vers le haut. Toutes les cotes viennent de parametres#Params.

Utilisation dans un autre script :
    import runpy
    C = runpy.run_path(r"...\\scripts\\berceau_commun.py")
    N = C["niveaux"]()
"""
import math
import FreeCAD as App
import Part

V = App.Vector


def _params():
    return App.getDocument("parametres").getObject("Params")


def val(alias):
    q = _params().get(alias)
    return float(q.Value) if hasattr(q, "Value") else float(q)


def niveaux():
    """Cotes dérivées de l'implantation validée (disposition superposée)."""
    n = {}
    n["R_ext"] = val("anneau_d_ext") / 2           # 39.75 : rayon extérieur du berceau
    n["R_int"] = val("anneau_d_int") / 2           # 37.75
    n["LT"] = val("tube_longueur")
    n["EP"] = val("plateau_ep")
    n["b_w"], n["b_h"], n["b_l"] = val("batt_largeur"), val("batt_hauteur"), val("batt_longueur")
    n["zb0"] = -math.sqrt(n["R_ext"] ** 2 - (n["b_w"] / 2) ** 2) + 0.5   # dessous batterie
    n["zb1"] = n["zb0"] + n["b_h"]                                        # dessus batterie
    n["zp0"] = n["zb1"] + 0.5                                             # dessous plateau
    n["zp1"] = n["zp0"] + n["EP"]                                         # dessus plateau
    n["zpi0"] = n["zp1"]                       # Pi posée directement sur 4 îlots du plateau
    n["yb0"] = val("berceau_y_batt")
    n["yb1"] = n["yb0"] + n["b_l"]
    n["cam_ep"] = val("cam_hauteur")
    n["y_cam0"] = n["LT"] - n["cam_ep"]                                   # dos de la carte caméra
    n["y_supcam1"] = n["y_cam0"] - val("cam_entretoise_h")                # face avant du support caméra
    n["y_supcam0"] = n["y_supcam1"] - val("cam_support_ep")               # face arrière du support caméra
    n["y_pi1"] = n["y_supcam0"] - 0.5
    n["y_pi0"] = n["y_pi1"] - val("pi_longueur")
    # trous de la Pi : ports vers l'arrière -> trous côté avant
    n["pi_trous"] = [(sx * val("pi_trous_x") / 2, n["y_pi1"] - val("pi_trou_bord") - k * val("pi_trous_y"))
                     for sx in (-1, 1) for k in (0, 1)]
    n["y_coupe"] = n["y_pi0"] - 2.6                                       # jonction des 2 modules
    n["y_debut"] = val("berceau_y_debut")
    n["x_rail_in"] = n["b_w"] / 2 + val("berceau_jeu_batt")
    n["x_rail_out"] = n["x_rail_in"] + val("berceau_rail_ep")
    return n


# ---------- primitives (axe Y) ----------
def cyl(r, y0, h):
    return Part.makeCylinder(r, h, V(0, y0, 0), V(0, 1, 0))


def boite(x0, x1, y0, y1, z0, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def trou_y(x, z, y0, h, d):
    """Perçage cylindrique parallèle à l'axe du tube."""
    return Part.makeCylinder(d / 2, h, V(x, y0, z), V(0, 1, 0))


def trou_z(x, y, z_haut, profondeur, d):
    """Perçage vertical (vers le bas) depuis z_haut."""
    return Part.makeCylinder(d / 2, profondeur, V(x, y, z_haut - profondeur), V(0, 0, 1))


def hexagone_y(x, z, y0, h, plats):
    """Logement d'écrou hexagonal, axe parallèle à Y."""
    r = plats / math.sqrt(3)
    pts = [V(x + r * math.cos(math.radians(60 * i)), y0, z + r * math.sin(math.radians(60 * i)))
           for i in range(7)]
    face = Part.Face(Part.makePolygon(pts))
    return face.extrude(V(0, h, 0))


# ---------- éléments du berceau ----------
def plateau(n, y0, y1):
    """Plateau : dalle horizontale découpée au rayon du berceau (guide aussi dans le tube)."""
    return boite(-50, 50, y0, y1, n["zp0"], n["zp1"]).common(cyl(n["R_ext"], y0, y1 - y0))


def cadre(n, y0, ep, type_bas, coupe_haut=True):
    """
    Cadre transversal (disque évidé).
      type_bas = "ouvert"  : la batterie passe à travers (cadre en C, ouvert en bas)
                 "butee"   : fenêtre plus petite que la batterie (butée + passage des câbles)
                 "plein"   : pas de batterie à cet endroit, seulement une grande fenêtre centrale
      coupe_haut = True : rien au-dessus du plateau -> pièce imprimable à plat, plateau sur le lit,
                          sans support.
    """
    d = cyl(n["R_ext"], y0, ep)
    if coupe_haut:
        d = d.cut(boite(-50, 50, y0 - 1, y0 + ep + 1, n["zp1"], 50))
    else:
        # fenêtre au-dessus du plateau (passage de l'électronique et des câbles)
        d = d.cut(cyl(n["R_int"], y0 - 1, ep + 2).common(boite(-50, 50, y0 - 1, y0 + ep + 1, n["zp1"], 50)))
    if type_bas == "ouvert":
        d = d.cut(boite(-n["x_rail_in"], n["x_rail_in"], y0 - 1, y0 + ep + 1, -50, n["zp0"]))
    elif type_bas == "butee":
        m = 3.0
        d = d.cut(boite(-n["b_w"] / 2 + m, n["b_w"] / 2 - m, y0 - 1, y0 + ep + 1,
                        n["zb0"] + m, n["zb1"] - m))
    elif type_bas == "plein":
        d = d.cut(cyl(n["R_int"] - 4, y0 - 1, ep + 2).common(boite(-50, 50, y0 - 1, y0 + ep + 1, -50, n["zp0"])))
    return d


def fixations_jonction(y_face, cote):
    """
    Trous M3 de jonction entre modules, dans les joues des cadres.
    cote = "arriere" : logements d'écrou sur la face arrière du cadre de jonction.
    Renvoie (perçages, logements).
    """
    ep = val("berceau_cadre_ep")
    pts = [(sx * 31.0, z) for sx in (-1, 1) for z in (-18.0, -4.0)]
    percages, logements = None, None
    for (x, z) in pts:
        t = trou_y(x, z, y_face - ep - 1, ep + 2, val("vis_d"))
        percages = t if percages is None else percages.fuse(t)
        if cote == "arriere":
            h = hexagone_y(x, z, y_face - ep - 0.01, val("ecrou_ep"), val("ecrou_plats"))
            logements = h if logements is None else logements.fuse(h)
    return percages, logements, pts


def fentes_collier(cx0, cx1, cy0, cy1, n):
    """Deux paires de fentes pour colliers de serrage autour d'un composant posé sur le plateau."""
    L, W = val("collier_fente_l"), val("collier_fente_w")
    fentes = None
    for y in (cy0 + 8, cy1 - 8):
        for x in (cx0 - 1.5 - W, cx1 + 1.5):
            f = boite(x, x + W, y - L / 2, y + L / 2, n["zp0"] - 1, n["zp1"] + 1)
            fentes = f if fentes is None else fentes.fuse(f)
    return fentes


def fantomes(n):
    """Volumes des composants (pour vérifier les collisions et pour l'affichage)."""
    y_e = n["yb0"] + 3
    zp1 = n["zp1"]
    pi_w, pi_h = val("pi_largeur"), val("pi_hauteur")
    cam_l, cam_h = val("cam_longueur"), val("cam_largeur")
    f = {
        "Batterie": (boite(-n["b_w"] / 2, n["b_w"] / 2, n["yb0"], n["yb1"], n["zb0"], n["zb1"]), (0.15, 0.3, 0.8)),
        "Pi5": (boite(-pi_w / 2, pi_w / 2, n["y_pi0"], n["y_pi1"], n["zpi0"], n["zpi0"] + pi_h), (0.1, 0.6, 0.2)),
        "Camera": (boite(-cam_l / 2, cam_l / 2, n["y_cam0"], n["LT"], -cam_h / 2, cam_h / 2), (0.2, 0.2, 0.2)),
        "UBEC": (boite(-27, -27 + val("ubec_largeur"), y_e, y_e + val("ubec_longueur"), zp1, zp1 + val("ubec_hauteur")), (0.9, 0.5, 0.1)),
        "ADS1115": (boite(2, 2 + val("adc_largeur"), y_e, y_e + val("adc_longueur"), zp1, zp1 + val("adc_hauteur")), (0.6, 0.1, 0.6)),
        # colonne gauche : UBEC puis alimentation ; colonne droite : ADS1115 puis distribution
        "Alimentation": (boite(-27, -27 + val("alim_largeur"), y_e + val("ubec_longueur") + 3,
                               y_e + val("ubec_longueur") + 3 + val("alim_longueur"), zp1, zp1 + val("alim_hauteur")), (0.9, 0.8, 0.1)),
        "Distribution": (boite(3, 3 + val("distrib_largeur"), y_e + val("adc_longueur") + 3,
                               y_e + val("adc_longueur") + 3 + val("distrib_longueur"),
                               zp1, zp1 + val("distrib_hauteur")), (0.8, 0.2, 0.2)),
    }
    return f


MODELISATION = r"C:\Users\theoy\Documents\Projets\ROV\modelisation"


def enregistrer(nom_doc, nom_objet, forme):
    """Enregistre la forme dans pieces/<nom_doc>.FCStd et exports/<nom_doc>.stl."""
    import os
    import Mesh
    chemin = os.path.join(MODELISATION, "pieces", nom_doc + ".FCStd")
    doc = App.listDocuments().get(nom_doc)
    if doc is None:
        doc = App.openDocument(chemin) if os.path.exists(chemin) else App.newDocument(nom_doc)
    for o in list(doc.Objects):
        doc.removeObject(o.Name)
    obj = doc.addObject("Part::Feature", nom_objet)
    obj.Shape = forme
    doc.recompute()
    doc.saveAs(chemin)
    stl = os.path.join(MODELISATION, "exports", nom_doc + ".stl")
    Mesh.export([obj], stl)
    print("Enregistré : %s | STL : %s" % (chemin, stl))
    return doc


def vue_controle(n, pieces, fant, nom_doc="berceau_vue"):
    """Document non enregistré : pièces + composants (transparents) + tube."""
    vue = App.listDocuments().get(nom_doc) or App.newDocument(nom_doc)
    for o in list(vue.Objects):
        vue.removeObject(o.Name)

    def ajouter(nom, forme, couleur, transp=0):
        o = vue.addObject("Part::Feature", nom)
        o.Shape = forme
        try:
            o.ViewObject.ShapeColor = couleur
            o.ViewObject.Transparency = transp
        except Exception:
            pass
        return o

    for nom, forme in pieces.items():
        ajouter(nom, forme, (0.95, 0.95, 0.9))
    for k, (s, col) in fant.items():
        ajouter(k, s, col, 40)
    tube = cyl(n["R_ext"] + 0.25 + val("tube_paroi"), 0, n["LT"]).cut(cyl(n["R_ext"] + 0.25, -1, n["LT"] + 2))
    t = ajouter("Tube", tube, (0.6, 0.8, 1.0), 85)
    vue.recompute()
    return vue, t


def verifier(nom, piece, n, fant):
    """Contrôles : reste dans le tube, ne touche aucun composant, solide valide."""
    print("--- Vérifications %s ---" % nom)
    hors = piece.cut(cyl(n["R_ext"] + 1e-3, -10, n["LT"] + 20))
    print("  Dépasse du rayon du berceau : %.3f mm3 %s" % (hors.Volume, "OK" if hors.Volume < 1e-3 else "PROBLÈME"))
    for k, (s, _) in fant.items():
        inter = piece.common(s).Volume
        if inter > 1e-3:
            print("  COLLISION avec %s : %.1f mm3" % (k, inter))
    print("  Solide valide : %s | volume %.1f cm3 | masse PLA ~%.0f g (plein) "
          % (piece.isValid(), piece.Volume / 1000, piece.Volume / 1000 * 1.24))
