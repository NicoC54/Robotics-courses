# Fiche de Cours : Pistage de cible (gestion de piste, association de données, radar)

Un filtre de Kalman suppose qu'on sait **à qui** appartient chaque mesure. En vrai, un capteur
renvoie aussi du bruit, des fausses alarmes et d'autres objets. Le pistage, c'est le filtre
**plus** la logique qui décide quelles mesures utiliser.

---

## 1. Le modèle de mouvement de la cible

On ne connaît pas les commandes de la cible. Modèle le plus courant : **vitesse constante (CV)**,
avec une accélération inconnue traitée comme un bruit blanc de densité $q$.

$$x = [p,\ v] \qquad F = \begin{bmatrix} I & \Delta t\, I \\ 0 & I \end{bmatrix} \qquad Q = q \begin{bmatrix} \frac{\Delta t^3}{3} I & \frac{\Delta t^2}{2} I \\ \frac{\Delta t^2}{2} I & \Delta t\, I \end{bmatrix}$$

| $q$ | Effet |
|---|---|
| petit | estimation lisse, mais en retard dans les virages |
| grand | suit les manœuvres, mais bruitée |

Pour une cible qui alterne vol calme et manœuvres : voir la fiche IMM (10).

---

## 2. La gestion de piste : une machine à états

| État | Sens | Transition |
|---|---|---|
| **SEARCH** | pas de piste | 2 détections compatibles → TENTATIVE / TRACK |
| **TENTATIVE** | piste provisoire | confirmée après M détections sur N → TRACK ; un échec → SEARCH |
| **TRACK** | piste confirmée | pas de mesure depuis $T_{coast}$ → COAST |
| **COAST** | on prédit sans mesure | mesure acceptée → TRACK ; trop longtemps → SEARCH |

### Pourquoi confirmer avant de démarrer ?

Une seule fausse alarme ne doit pas créer une piste. Règle simple : la 2e détection doit tomber
dans la porte χ² prédite à partir de la 1re. Règle plus générale : **M sur N** (par exemple 3
détections sur 4 balayages).

**Exemple :** fausse alarme 1 fois sur 100 par image. Avec une confirmation sur 2 images
consécutives compatibles, le risque de fausse piste devient de l'ordre de 1 sur 10 000.

### Pourquoi COAST ?

Une cible cachée 0,3 s (occultation) ne doit pas faire tout recommencer. On continue à prédire,
la covariance grandit, la porte s'élargit, et la piste se raccroche à la prochaine mesure.

---

## 3. L'association de données : à qui est cet écho ?

### Le plus proche voisin (NN)

Pour chaque piste, on prend la mesure de plus petit NIS, si elle passe la porte χ².

| Méthode | Principe | Quand |
|---|---|---|
| **Plus proche voisin (NN)** | une mesure par piste, la plus proche (NIS) | peu d'objets, bien séparés |
| **GNN** (global) | affectation optimale de toutes les mesures (algorithme hongrois) | plusieurs pistes proches |
| **PDA / JPDA** | moyenne pondérée de toutes les mesures dans la porte | beaucoup de fouillis |
| **MHT** | garde plusieurs hypothèses d'association | cas les plus durs, coûteux |

### Un piège classique : son propre écho

Un radar au sol voit **aussi le drone suiveur**. Sans précaution, la piste « cible » peut sauter
sur le suiveur quand ils sont proches. Solution : le suiveur connaît sa propre position (sa
navigation), on la traite comme un **objet connu** et chaque écho va au plus proche des deux.

---

## 4. Le radar : un capteur polaire

Un radar mesure, depuis son site $c$ :

$$d = p - c,\quad r = \|d\|,\quad \text{az} = \text{atan2}(d_y, d_x),\quad \text{el} = \text{atan2}\big(d_z, \|d_{xy}\|\big),\quad \dot r = \frac{d \cdot v}{r}$$

| Composante | Bruit typique | Conséquence |
|---|---|---|
| distance $r$ | quelques mètres | **précis le long de la visée** |
| azimut, site | quelques mrad | erreur latérale = $r \times \sigma_{angle}$, **grandit avec la distance** |
| vitesse radiale $\dot r$ | < 1 m/s | ne voit que la vitesse **le long** de la visée |

**Exemple :** à 1 km, $\sigma_{az} = 5$ mrad → 5 m d'erreur latérale, contre 3 m en distance.
L'incertitude a la forme d'une **galette** perpendiculaire à la ligne de visée.

### Deux façons de l'utiliser

1. **EKF en polaire (recommandé) :** $h(x)$ = la formule ci-dessus, Jacobienne $4 \times 6$. Le bruit reste gaussien dans l'espace où il est vraiment gaussien.
2. **Conversion en cartésien :** pratique pour **démarrer** une piste (position + covariance), mais la conversion d'une gaussienne polaire n'est plus gaussienne à grande distance.

### Plusieurs radars

Deux radars à des sites différents voient la cible sous des angles différents. Leurs galettes se
croisent, et l'erreur latérale baisse fortement. Le gain dépend de la géométrie (dilution de
précision, GDOP) : deux radars alignés avec la cible n'apportent presque rien.

---

## 5. Aide-mémoire

| Question | Réponse |
|---|---|
| Pourquoi confirmer une piste ? | une fausse alarme ne doit pas créer une piste |
| À quoi sert COAST ? | survivre à une courte occultation |
| Association la plus simple ? | plus proche voisin au sens du NIS, dans la porte χ² |
| Forme de l'incertitude radar ? | une galette perpendiculaire à la visée |
| Pourquoi un EKF polaire ? | le bruit est gaussien en polaire, pas en cartésien |

---

## Application dans un projet réel

Projet [Drone-Follow-Me-Project](https://github.com/NicoC54/Drone-Follow-Me-Project) :

* `follow_me_core/src/track_manager.cpp` : confirmation sur 2 détections, TRACK / COAST / SEARCH (caméra).
* `follow_me_core/src/radar_model.cpp` : `radarMeasure`, `radarJacobian`, `radarToCartesian`, simulateur avec fouillis.
* `follow_me_core/src/fusion_tracker.cpp` : `processRadar()`, association cible / écho propre / fouillis, confirmation M sur N, jusqu'à 3 radars.
