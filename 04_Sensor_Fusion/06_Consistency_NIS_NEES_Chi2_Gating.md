# Fiche de Cours : Cohérence d'un filtre de Kalman (NIS, NEES, test χ², forme de Joseph)

Un filtre peut donner une estimation **fausse** tout en se croyant **précis**. Cette fiche donne
les outils pour le détecter : rejeter une mesure aberrante, vérifier que la covariance `P` dit
la vérité, et garder `P` valide numériquement.

---

## 1. L'innovation : ce que la mesure apporte de neuf

À chaque mesure $z$, le filtre compare ce qu'il **attendait** à ce qu'il **reçoit** :

$$y = z - h(\hat{x}^-) \qquad S = H P^- H^T + R$$

| Symbole | Sens | Dimension |
|---|---|---|
| $y$ | innovation (l'écart mesuré - prédit) | $m \times 1$ |
| $H$ | Jacobienne de $h$ en $\hat{x}^-$ | $m \times n$ |
| $S$ | covariance **attendue** de l'innovation | $m \times m$ |

Si le filtre est cohérent, $y$ suit une gaussienne centrée de covariance $S$.

---

## 2. Le NIS et le test χ² : rejeter une mesure aberrante

### Le NIS (Normalised Innovation Squared)

$$\text{NIS} = y^T S^{-1} y$$

C'est la **distance de Mahalanobis** au carré : l'écart, mesuré en « nombre d'écarts-types »,
en tenant compte des corrélations.

**Exemple simple (1D) :** $S = 4$ (écart-type 2), $y = 6$. NIS $= 36/4 = 9$, soit 3 écarts-types.

### La propriété clé

Si le filtre est cohérent, le NIS suit une loi du **χ² à $m$ degrés de liberté**
($m$ = dimension de la mesure). Sa moyenne vaut $m$.

### Le test (« gating »)

On rejette la mesure si $\text{NIS} > \gamma$, avec $\gamma$ pris dans la table du χ² :

| $m$ (dimension de la mesure) | 95 % | 99 % | 99,9 % |
|---|---|---|---|
| 1 | 3,84 | 6,63 | 10,83 |
| 2 | 5,99 | 9,21 | 13,82 |
| 3 | 7,81 | 11,34 | 16,27 |
| 4 | 9,49 | 13,28 | 18,47 |

**Exemple :** caméra qui mesure $[u, v, s]$, donc $m = 3$. Seuil à 99,9 % : $\gamma = 16{,}27$.
Une bonne mesure n'est rejetée qu'une fois sur 1000.

### Pièges

* **Le seuil dépend de $m$.** Si une mesure passe de 3 à 2 composantes (par exemple on ne garde que la direction), il faut changer de seuil.
* **Un filtre trop confiant (P trop petit) rejette les bonnes mesures.** $S$ est petit, donc le NIS explose. Le filtre « devient sourd » et diverge. Avant d'élargir le seuil, vérifie le réglage de $Q$ et $R$.
* **Un test χ² n'est pas une gestion de piste.** Il dit « cette mesure est incompatible », pas « la cible est perdue ».

---

## 3. Le NEES : la covariance dit-elle la vérité ?

En simulation, on connaît la vérité $x$. On calcule :

$$\text{NEES} = (x - \hat{x})^T P^{-1} (x - \hat{x})$$

Si le filtre est cohérent, sa moyenne vaut $n$ (dimension de l'état).

| NEES moyen | Diagnostic | Cause habituelle |
|---|---|---|
| $\approx n$ | cohérent | - |
| $\gg n$ | **trop confiant** : l'erreur réelle dépasse ce que $P$ annonce | $Q$ ou $R$ trop petits, biais non modélisé, latence ignorée |
| $\ll n$ | trop prudent : $P$ trop grand | $Q$ ou $R$ trop grands (filtre lent, mais sûr) |

**Exemple :** état $[p, v]$ en 3D, $n = 6$. Un NEES moyen de 44 veut dire que les erreurs sont
environ $\sqrt{44/6} \approx 2{,}7$ fois plus grandes que ce que le filtre croit.

### NIS ou NEES ?

| | NIS | NEES |
|---|---|---|
| Besoin de la vérité | **Non** | Oui |
| Utilisable en vol réel | Oui | Non (simulation seulement) |
| Usage | rejet de mesures, surveillance en ligne | validation, réglage de $Q$ et $R$ |

> **Astuce de diagnostic.** Le NEES global peut cacher un problème sur un seul axe. Calcule
> aussi l'erreur **le long d'une direction** (par exemple la ligne de visée d'une caméra),
> divisée par l'écart-type de $P$ sur cet axe : $e_n / \sqrt{n^T P n}$. Il doit rester sous 3
> environ 99 % du temps.

---

## 4. La forme de Joseph : garder P valide

La mise à jour « classique » $P^+ = (I - KH) P^-$ n'est exacte que pour le gain optimal. Avec
les arrondis, $P$ peut perdre sa symétrie, voire devenir non positive : le filtre diverge.

La **forme de Joseph** est valable pour **n'importe quel gain** et reste symétrique :

$$P^+ = (I - KH) P^- (I - KH)^T + K R K^T$$

```cpp
const Mat6 IKH = Mat6::Identity() - K * H;
P = IKH * P * IKH.transpose() + K * R * K.transpose();
```

À utiliser dès que le gain est modifié (mise à jour partielle, mesure dégradée) ou quand le
filtre tourne longtemps.

---

## 5. Résolution de S : jamais d'inverse explicite

```cpp
// NIS sans inverser S (plus stable et plus rapide)
const double nis = y.dot(S.ldlt().solve(y));
// Gain : K = P H^T S^-1  ->  on résout S K^T = H P
const MatK K = S.ldlt().solve(H * P).transpose();
```

---

## 6. Aide-mémoire

| Question | Réponse |
|---|---|
| NIS moyen attendu ? | $m$, la dimension de la mesure |
| NEES moyen attendu ? | $n$, la dimension de l'état |
| Seuil χ² pour $m = 3$ à 99,9 % ? | 16,27 |
| NEES $\gg n$ ? | filtre trop confiant |
| Pourquoi Joseph ? | valable pour tout gain, garde $P$ symétrique et positive |

---

## Application dans un projet réel

Projet [Drone-Follow-Me-Project](https://github.com/NicoC54/Drone-Follow-Me-Project) :

* `follow_me_core/src/ekf.cpp` : `innovation()` calcule NIS, `update()` utilise la forme de Joseph.
* `follow_me_core/src/track_manager.cpp` : rejet χ² des détections caméra (seuil 16,27).
* `follow_me_core/src/nav_eskf.cpp` : `correct()` rejette un saut de GNSS par un test χ².
* Un NEES de 44 au lieu de 6 a révélé un traqueur trop confiant : l'incertitude de la pose de la caméra n'était pas prise en compte.
