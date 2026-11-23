# Fiche de Cours : La caméra comme capteur d'un filtre de Kalman (modèle, Jacobienne, rétroprojection)

Les fiches 07 (calibration) et 09 (PnP) donnent le modèle sténopé. Ici on s'en sert pour
**estimer la position 3D d'une cible** avec un EKF : ce que la caméra mesure vraiment, la
Jacobienne à savoir dériver, et ce qui se passe quand la mesure est incomplète.

---

## 1. Ce que la caméra mesure

Une caméra seule ne mesure **pas** la distance. Elle mesure une **direction** (le pixel). Pour
une cible de taille connue $W$, la **taille apparente** $s$ donne en plus la profondeur.

$$z = \begin{bmatrix} u \\ v \\ s \end{bmatrix} = \begin{bmatrix} c_x + f\, x_c / z_c \\ c_y + f\, y_c / z_c \\ f\, W / z_c \end{bmatrix}$$

avec $r_c = [x_c, y_c, z_c]^T = R_{cw}\,(p - p_{cam})$ la cible dans le repère caméra
($x$ à droite, $y$ en bas, $z$ le long de l'axe optique).

**Exemple simple :** $f = 400$ px, $W = 0{,}5$ m, $s = 20$ px → $z_c = 400 \times 0{,}5 / 20 = 10$ m.
Une erreur de 1 px sur $s$ donne $\approx 0{,}5$ m d'erreur de distance. **La distance est la
composante la moins précise**, et elle se dégrade comme $z_c^2$.

---

## 2. La Jacobienne (à savoir dériver au tableau)

On veut $H = \partial z / \partial p$. Par la règle de la chaîne :

$$H = \frac{\partial z}{\partial r_c}\cdot\frac{\partial r_c}{\partial p} = J(r_c)\, R_{cw}$$

$$J(r_c) = \begin{bmatrix} f/z_c & 0 & -f\,x_c/z_c^2 \\ 0 & f/z_c & -f\,y_c/z_c^2 \\ 0 & 0 & -f\,W/z_c^2 \end{bmatrix}$$

Pour un état $[p, v]$, $H = [\,J R_{cw}\ \ 0_{3\times3}\,]$ : la caméra ne voit pas la vitesse
directement, elle l'observe à travers le temps.

> **Vérification systématique :** comparer $H$ analytique à des différences finies,
> $(h(p + \epsilon e_i) - h(p - \epsilon e_i)) / 2\epsilon$. C'est le premier test unitaire à écrire.

---

## 3. La rétroprojection : démarrer une piste

Un EKF a besoin d'un état initial. On inverse le modèle :

$$z_c = \frac{f W}{s} \qquad x_c = \frac{(u - c_x)\, z_c}{f} \qquad y_c = \frac{(v - c_y)\, z_c}{f}$$
$$p = p_{cam} + R_{cw}^T\, r_c$$

Covariance initiale par propagation linéaire : $P_0 = G\, R\, G^T$, avec $G = \partial p / \partial z$.

---

## 4. Le bruit de la mesure (R) : le mesurer, pas le deviner

| Composante | Ce qui le crée | Comment le régler |
|---|---|---|
| $u, v$ | bruit de détection, flou, synchronisation | écart-type mesuré contre la vérité terrain (simulation) |
| $s$ | bords anti-crénelés, érosion des petits objets | idem, **et chercher un biais** |

**Piège classique : le biais de taille.** Un cercle englobant sur un objet anti-crénelé est
souvent ~0,3 px trop grand. À 10 m pour 20 px, c'est 15 cm de biais de distance permanent. Un
biais n'est pas un bruit : $R$ ne le corrige pas, il faut le soustraire.

### L'incertitude de la pose de la caméra

Si la position du drone est connue à $\sigma_p$ près et son attitude à $\sigma_\theta$ près, la
cible semble bouger aussi :

$$R_{\text{total}} = R_{\text{détecteur}} + J R_{cw}\, P_{cam}\, R_{cw}^T J^T + (f\,\sigma_\theta)^2\, I_{uv}$$

**Exemple :** $\sigma_\theta = 0{,}5°$ et $f = 400$ px → 3,5 px d'erreur, bien plus que le
bruit du détecteur (1 px). L'ignorer rend le filtre **trop confiant** (NEES élevé).

---

## 5. Mesure incomplète : la direction seule

Quand la cible est **tronquée** (bord de l'image, occultation partielle), la taille apparente
est fausse, mais le centre reste utilisable. On fusionne alors seulement $[u, v]$ :
$H$ = les 2 premières lignes, test χ² à **2** degrés de liberté.

**Piège :** en direction seule, la distance n'est plus observée. Si l'EKF est en coordonnées
cartésiennes, la linéarisation peut faire **dériver la distance**. Solution : bloquer la
correction le long de l'axe de visée (on projette le gain hors de cet axe).

### Taille inconnue (cible non coopérative)

Si $W$ est inconnue, la caméra ne donne que la direction. Il faut un autre capteur pour la
distance (radar, stéréo, lidar). Une fois la distance connue, on peut **apprendre** $W = s\, z_c / f$
et la caméra redevient un capteur 3D.

---

## 6. Aide-mémoire

| Question | Réponse |
|---|---|
| Que mesure une caméra seule ? | une direction |
| D'où vient la distance ? | de la taille apparente d'un objet de taille connue |
| Erreur de distance en fonction de $z$ ? | en $z^2$ |
| $H$ pour un état $[p, v]$ ? | $[\,J R_{cw}\ \ 0\,]$ |
| Biais de taille ? | à soustraire, $R$ ne le corrige pas |
| Pose de caméra incertaine ? | ajouter son effet à $R$ |

---

## Application dans un projet réel

Projet [Drone-Follow-Me-Project](https://github.com/NicoC54/Drone-Follow-Me-Project) :

* `follow_me_core/src/camera_model.cpp` : `project`, `jacobianPos`, `backproject`, `visible`.
* `follow_me_core/src/track_manager.cpp` : `cameraPoseNoise()`, `updateBearingOnly()`.
* `follow_me_ros/src/detector_node.cpp` : détection couleur (cercle englobant) et silhouette, biais de taille de 0,3 px corrigé.
* `follow_me_core/src/fusion_tracker.cpp` : taille de la cible apprise avec la distance radar.
