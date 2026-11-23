# Fiche de Cours : Contrôle d'attitude sur quaternion et mixeur avec désaturation

La fiche 05 construit la cascade avec des angles d'Euler. Ici, la version utilisée par les
autopilotes réels (PX4, contrôle géométrique) : de l'**accélération voulue** aux **vitesses des
moteurs**, sans angles d'Euler, avec une gestion propre de la saturation.

---

## 1. La chaîne complète

```
a_des (monde), ψ_des
  │ 1. F = m (a_des + g ẑ)              vecteur poussée voulu, inclinaison limitée
  │ 2. b3 = F/|F|, cap → R_des          attitude voulue
  │ 3. T = F · (R b3)                   poussée collective sur l'axe z ACTUEL
  │ 4. boucle P d'attitude (quaternion) → vitesses angulaires voulues
  │ 5. boucle PI de vitesses + gyro     → couples
  └ 6. mixeur + désaturation            → poussées des rotors → vitesses moteurs
```

**Idée clé :** un multirotor ne peut pousser que **le long de son axe z**. Pour accélérer
horizontalement, il doit **s'incliner**. La position commande donc l'attitude.

---

## 2. Étapes 1 à 3 : de l'accélération à l'attitude voulue

### Le vecteur poussée

$$F = m\,(a_{des} + g\,\hat{z}) \quad \text{(repère ENU, } z \text{ vers le haut)}$$

**Limite d'inclinaison :** si l'angle entre $F$ et $\hat{z}$ dépasse $\theta_{max}$, on réduit
la partie horizontale de $F$ en gardant sa partie verticale. **La tenue d'altitude passe avant
la vitesse horizontale.**

### L'attitude voulue

$$b_3 = F / \|F\| \qquad c = [\cos\psi,\ \sin\psi,\ 0]^T$$
$$b_2 = \frac{b_3 \times c}{\|b_3 \times c\|} \qquad b_1 = b_2 \times b_3 \qquad R_{des} = [\,b_1\ b_2\ b_3\,]$$

Le cap $\psi$ fixe la rotation autour de $b_3$. Il n'y a pas d'angles d'Euler, donc pas de
blocage de cardan.

### La poussée collective

$$T = F \cdot (R\, \hat{z}) \quad \text{(projection sur l'axe z ACTUEL, pas sur } b_3\text{)}$$

**Pourquoi ?** Tant que le drone n'est pas encore incliné comme voulu, pousser fort l'enverrait
dans la mauvaise direction. Projeter sur l'axe actuel évite de « monter en flèche » pendant une
grosse rotation.

---

## 3. Étape 4 : la boucle d'attitude sur quaternion

Erreur d'attitude, exprimée dans le repère du corps :

$$q_e = q^{-1} \otimes q_{des} \qquad \text{si } q_{e,w} < 0 : q_e \leftarrow -q_e$$
$$\omega_{des} = k_q \cdot 2\,\text{vec}(q_e) \quad \text{(saturé)}$$

* **Le changement de signe** choisit le chemin le plus court ($q$ et $-q$ sont la même rotation).
* $2\,\text{vec}(q_e) \approx$ le vecteur de rotation de l'erreur, pour une petite erreur.
* En pratique, on donne souvent un gain plus faible au lacet : il coûte le plus cher en couple.

---

## 4. Étape 5 : la boucle de vitesses angulaires

$$\tau = J\,\big(k_\omega\,(\omega_{des} - \omega) + k_i \textstyle\int (\omega_{des} - \omega)\, dt\big) + \omega \times J\omega$$

Le terme $\omega \times J\omega$ compense le **couple gyroscopique** (Euler) : il annule le
couplage entre axes lors des rotations rapides.

---

## 5. Étape 6 : le mixeur (allocation inverse)

L'allocation $A$ relie les poussées des 4 rotors à la poussée totale et aux 3 couples :

$$\begin{bmatrix} T \\ \tau_x \\ \tau_y \\ \tau_z \end{bmatrix} = A \begin{bmatrix} f_1 \\ f_2 \\ f_3 \\ f_4 \end{bmatrix} \qquad f = A^{-1} \begin{bmatrix} T \\ \tau \end{bmatrix} \qquad \omega_i = \sqrt{f_i / k_f}$$

(voir la fiche 02, module 3, pour construire $A$ dans toute géométrie).

### La désaturation : que sacrifier quand c'est impossible ?

Chaque rotor est limité à $[0, f_{max}]$. Si $A^{-1}$ demande plus, il faut **choisir**.

| Priorité | Grandeur | Pourquoi |
|---|---|---|
| 1 (la plus haute) | roulis, tangage | sans eux, le drone se retourne |
| 2 | poussée collective | on peut perdre un peu d'altitude |
| 3 (la plus basse) | lacet | le couple de lacet est faible et coûte cher, un cap en retard n'est pas dangereux |

**Algorithme en 3 niveaux :**

1. Garder la plus grande fraction $k \in [0, 1]$ du couple de lacet qui tient dans les limites (dichotomie sur $k$). **Ne pas l'abandonner entièrement**, sinon le drone ne peut plus tourner pendant qu'il s'incline fort.
2. Si roulis + tangage seuls ne tiennent pas, décaler la poussée collective (l'altitude cède).
3. Si c'est encore impossible, réduire roulis/tangage et centrer dans la plage.

> **Piège vécu :** une désaturation qui coupe tout le lacet dès qu'un moteur sature. En
> virage serré, le drone ne tourne plus du tout. Un test unitaire qui demande « inclinaison
> forte + lacet » le révèle immédiatement.

---

## 6. Séparation des échelles de temps

| Boucle | Fréquence typique | Bande passante |
|---|---|---|
| Moteurs (ESC) | > 1 kHz | constante de temps ~20-50 ms |
| Vitesses angulaires | 500 Hz - 1 kHz | ~20-50 rad/s |
| Attitude | 250-500 Hz | ~5-10 rad/s |
| Position / vitesse | 50-100 Hz | ~1-2 rad/s |

Règle : chaque boucle **3 à 10 fois** plus rapide que celle qui la commande. Sinon la boucle
externe « voit » la dynamique interne et oscille.

---

## 7. Aide-mémoire

| Question | Réponse |
|---|---|
| Pourquoi projeter $T$ sur l'axe actuel ? | ne pas pousser dans la mauvaise direction pendant la rotation |
| Pourquoi changer le signe de $q_e$ ? | prendre le chemin le plus court |
| Que sacrifier en premier en saturation ? | le lacet, partiellement |
| Rôle de $\omega \times J\omega$ ? | compenser le couplage gyroscopique |
| Pourquoi pas d'Euler ? | pas de blocage de cardan, une seule formule pour toutes les attitudes |

---

## Application dans un projet réel

Projet [Drone-Follow-Me-Project](https://github.com/NicoC54/Drone-Follow-Me-Project) :

* `follow_me_core/src/attitude_control.cpp` : `MulticopterController::update()` (étapes 1 à 5) et `mix()` (désaturation en 3 niveaux).
* `follow_me_core/src/quadrotor.cpp` : `allocationMatrix`, modèle de moteur du 1er ordre.
* `follow_me_gazebo/src/flight_controller.cpp` : tout tourne dans un plugin Gazebo à 500 Hz.
* Test `ReproducesFeasibleRequestsAndPrioritisesRollPitch` dans `test/test_quadrotor.cpp`.
