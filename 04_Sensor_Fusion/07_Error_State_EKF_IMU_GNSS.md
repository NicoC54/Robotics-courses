# Fiche de Cours : EKF à erreur d'état (ESKF), navigation IMU + GNSS + baro + magnéto

Comment un drone sait **où il est**, à quelle vitesse il va et comment il est orienté. C'est la
méthode des autopilotes (PX4 EKF2, ArduPilot EKF3 en sont des variantes).

---

## 1. Le problème

| Capteur | Mesure | Fréquence | Qualité |
|---|---|---|---|
| IMU (accéléromètre + gyroscope) | force spécifique $f^B$, vitesse angulaire $\omega^B$ | 200 à 1000 Hz | très rapide, mais **biais qui dérivent** : intégrée seule, elle diverge en secondes |
| GNSS | position, vitesse | 5 à 10 Hz | lent, bruité (~1 m), mais **ne dérive pas** |
| Baromètre | altitude | 25 à 50 Hz | bruité, sans dérive à court terme |
| Magnétomètre | cap | 50 Hz | perturbé, mais donne le cap absolu |

**Idée :** l'IMU donne la dynamique fine, les autres capteurs corrigent la dérive.

---

## 2. Pourquoi « à erreur d'état » ?

Un EKF classique mettrait l'attitude (quaternion, 4 composantes, contrainte $\|q\| = 1$)
directement dans l'état. Problèmes : la contrainte, la covariance $4 \times 4$ singulière, et
une dynamique très non linéaire.

L'ESKF sépare deux choses :

| | État **nominal** $x$ | État d'**erreur** $\delta x$ |
|---|---|---|
| Contenu | $p, v, q, b_a, b_g$ (16 composantes) | $\delta p, \delta v, \delta\theta, \delta b_a, \delta b_g$ (**15**) |
| Propagé par | l'IMU, **non linéaire**, exact | le filtre de Kalman, **linéaire** |
| Taille | grand | **petit** (toujours proche de 0) |

L'erreur d'attitude $\delta\theta$ est un **petit vecteur de rotation** (3 composantes) : plus
de contrainte de norme, et la linéarisation est excellente puisque l'erreur reste petite.

$$q_{\text{vrai}} = q \otimes \exp(\delta\theta / 2)$$

---

## 3. Prédiction (à chaque mesure IMU)

### Étape 1 : état nominal (non linéaire)

On corrige les mesures de leurs biais estimés, puis on intègre :

$$\omega = \omega_m - b_g \qquad a^W = R(q)\,(f_m - b_a) + g$$
$$p \leftarrow p + v\,\Delta t + \tfrac{1}{2} a^W \Delta t^2 \qquad v \leftarrow v + a^W \Delta t \qquad q \leftarrow q \otimes \exp(\omega \Delta t)$$

Les biais restent constants dans la prédiction.

### Étape 2 : dynamique de l'erreur (à savoir dériver)

$$\dot{\delta p} = \delta v$$
$$\dot{\delta v} = -R\,[f_m - b_a]_\times\, \delta\theta - R\, \delta b_a$$
$$\dot{\delta\theta} = -[\omega_m - b_g]_\times\, \delta\theta - \delta b_g$$
$$\dot{\delta b_a} = w_{ba} \qquad \dot{\delta b_g} = w_{bg} \quad \text{(marches aléatoires)}$$

**Sens physique de $\dot{\delta v}$ :** une erreur d'inclinaison $\delta\theta$ fait projeter la
force spécifique (environ $g$ vers le haut en vol stationnaire) dans la mauvaise direction.
1° d'erreur d'inclinaison = $9{,}81 \times 0{,}017 \approx 0{,}17$ m/s² d'accélération fantôme.
C'est pour cela que le GNSS **observe** l'inclinaison.

$[a]_\times$ est la matrice antisymétrique du produit vectoriel ($[a]_\times b = a \times b$).

On en déduit $F_x = I + A\,\Delta t$ (matrice $15 \times 15$), puis :

$$P \leftarrow F_x P F_x^T + Q_d$$

---

## 4. Correction (à chaque mesure lente)

Exemple GNSS position : $y = p_{\text{GNSS}} - p$, et $H = [I_3\ 0\ 0\ 0\ 0]$.

1. Gain, test χ², puis $\delta x = K y$ et mise à jour de $P$ (forme de Joseph).
2. **Injection** : on ajoute l'erreur à l'état nominal. $p \leftarrow p + \delta p$, …, et $q \leftarrow q \otimes \exp(\delta\theta/2)$.
3. **Remise à zéro** : $\delta x \leftarrow 0$. (En toute rigueur $P \leftarrow G P G^T$, avec $G \approx I$ pour de petites erreurs.)

| Capteur | Innovation | $H$ non nul sur |
|---|---|---|
| GNSS position | $p_m - p$ | $\delta p$ |
| GNSS vitesse | $v_m - v$ | $\delta v$ |
| Baromètre | $z_m - p_z$ | $\delta p_z$ |
| Magnétomètre (cap) | $\text{wrap}(\psi_m - \psi)$ | $\delta\theta_z$ (environ) |

> **Piège :** l'innovation de cap doit être ramenée dans $]-\pi, \pi]$. Sinon, un cap qui passe
> de 179° à -179° donne une innovation de 358°.

---

## 5. Observabilité (question d'entretien classique)

| Grandeur | Observable ? | Comment |
|---|---|---|
| Position, vitesse | Oui | GNSS directement |
| Roulis, tangage | Oui | via $\dot{\delta v}$ : une erreur d'inclinaison crée une erreur de vitesse que le GNSS voit |
| Lacet | **Mal** en vol stationnaire | il faut une accélération horizontale, ou le **magnétomètre** |
| Biais accéléromètre vertical | Oui | GNSS + baro |
| Biais accéléromètre horizontaux | **Peu**, confondus avec l'inclinaison | séparés seulement quand le drone manœuvre |
| Biais gyroscope | Oui, lentement | via la dérive de l'attitude |

---

## 6. Aide-mémoire

| Question | Réponse |
|---|---|
| Pourquoi 15 états et pas 16 ? | l'erreur d'attitude a 3 composantes, pas 4 |
| Pourquoi c'est plus linéaire ? | l'erreur reste petite, on linéarise autour de 0 |
| Qui propage l'état nominal ? | l'IMU, sans linéarisation |
| Que se passe-t-il après une correction ? | injection dans le nominal, puis erreur remise à 0 |
| Pourquoi le magnétomètre ? | le lacet est mal observable en vol stationnaire |

---

## Application dans un projet réel

Projet [Drone-Follow-Me-Project](https://github.com/NicoC54/Drone-Follow-Me-Project) :

* `follow_me_core/src/nav_eskf.cpp` : `predict()` (nominal + $F_x$), `correct()` générique avec test χ², `inject()`, `updateGnss/Baro/MagYaw()`.
* `follow_me_core/src/nav_sensors.cpp` : capteurs simulés avec biais en marche aléatoire.
* Tourne dans un plugin Gazebo à 500 Hz (IMU 250 Hz, mag 50, baro 25, GNSS 10 Hz). NEES moyen de 15,6 pour 15 états.
