# TP ROS2 – Asservissement Visuel (IBVS) avec marqueurs ArUco

## Description

Ce projet implémente une chaîne complète d’asservissement visuel basé image (IBVS – Image-Based Visual Servoing) sous ROS2.

Le système détecte 4 marqueurs ArUco, calcule l’erreur visuelle entre la configuration courante et une configuration désirée s*, applique une loi de commande IBVS simplifiée, puis transforme la vitesse caméra dans le repère outil du robot.

Projet réalisé dans le cadre d’un TP de Master 2.

---

## Architecture du système

Caméra (/image)  
→ Vision ArUco (/ibvs/s)  
→ Contrôle IBVS (/ibvs/v_c)  
→ Transformation repère caméra → outil (/ibvs/v_e)

---

## Description des nœuds

### 1. desired_aruco_reference_node.py
Permet de définir et enregistrer la configuration visuelle désirée s*.  
Appuyer sur la touche 's' pour sauvegarder la consigne.

---

### 2. vision_aruco_node.py
Détection en ligne de 4 marqueurs ArUco.  
Les centres sont ordonnés géométriquement :
- haut-gauche
- haut-droite
- bas-droite
- bas-gauche

Publication du vecteur de caractéristiques visuelles s.

---

### 3. ibvs_control_node.py
Calcul de l’erreur visuelle :

e = s − s*

Application de la loi de commande IBVS :

v = −λ L⁺ e

où :
- λ est le gain
- L est la matrice d’interaction simplifiée
- L⁺ est la pseudo-inverse

Hypothèses :
- profondeur constante Z
- mouvement plan (vx, vy uniquement)
- rotation négligée

---

### 4. vc_to_ve_node.py
Transformation de la vitesse exprimée dans le repère caméra vers le repère outil du robot à l’aide de la matrice adjointe :

v_e = Ad_T v_c

---

## Hypothèses et simplifications

- Profondeur supposée constante
- Matrice d’interaction simplifiée
- Commande limitée aux translations cartésiennes

Implémentation à visée pédagogique.

---

## Lancement des nœuds

1. Lancer la caméra
2. (Optionnel) Définir la consigne s*
3. Lancer le nœud vision
4. Lancer le nœud de contrôle IBVS
5. Lancer la transformation de repère
