# Fiche de Cours : IMM (plusieurs modèles en parallèle) et modèle de Singer

Une cible vole droit, puis freine, puis tourne. Un seul réglage de $q$ est toujours faux :
trop petit dans les manœuvres, trop grand en ligne droite. L'IMM fait tourner plusieurs modèles
et laisse les mesures dire lequel est le bon.

---

## 1. L'idée en une phrase

Plusieurs filtres de Kalman en parallèle, chacun avec son modèle. Chacun a une probabilité
$\mu_j$. Les mesures font monter la probabilité du modèle qui les explique le mieux.
L'estimation finale est la moyenne pondérée.

**Exemple simple :** 2 modèles.

| Modèle | Bon pour | $\mu$ en ligne droite | $\mu$ dans un virage |
|---|---|---|---|
| CALME : vitesse constante, $q$ petit | ligne droite, précis | ~0,9 | ~0,2 |
| MANŒUVRE : $q$ grand, ou Singer | freinage, virage | ~0,1 | ~0,8 |

---

## 2. Les 4 étapes d'un cycle

### 1. Interaction (mélange)

Le modèle peut changer entre deux pas, selon une matrice de transition $\Pi$
($\pi_{ij}$ = probabilité de passer de $i$ à $j$). Elle se règle avec un **temps de séjour**
moyen $T_s$ dans chaque modèle : $\pi_{ii} \approx 1 - \Delta t / T_s$.

$$\bar{c}_j = \sum_i \pi_{ij}\,\mu_i \qquad \mu_{i|j} = \frac{\pi_{ij}\,\mu_i}{\bar{c}_j}$$
$$x_{0j} = \sum_i \mu_{i|j}\, x_i \qquad P_{0j} = \sum_i \mu_{i|j}\left[P_i + (x_i - x_{0j})(x_i - x_{0j})^T\right]$$

Chaque filtre repart d'un mélange des états. C'est ce qui permet de **basculer vite**.

### 2. Prédiction

Chaque filtre prédit avec son propre modèle.

### 3. Mise à jour + vraisemblance

Chaque filtre fait sa mise à jour, et calcule la vraisemblance de son innovation :

$$\Lambda_j = \mathcal{N}(y_j;\ 0,\ S_j) \qquad \log \Lambda_j = -\tfrac{1}{2}\left(y_j^T S_j^{-1} y_j + \log\det(2\pi S_j)\right)$$

Puis $\mu_j \propto \Lambda_j\, \bar{c}_j$, normalisé à 1.

> **Calcul en log :** les vraisemblances sont souvent minuscules ($10^{-30}$). On travaille
> en log et on soustrait le maximum avant d'exponentier.

### 4. Combinaison (pour la sortie seulement)

$$\hat{x} = \sum_j \mu_j x_j \qquad P = \sum_j \mu_j\left[P_j + (x_j - \hat{x})(x_j - \hat{x})^T\right]$$

Le second terme compte le **désaccord** entre modèles : quand ils divergent, l'incertitude grandit.

---

## 3. Modèles qui n'ont pas le même état

Pour mélanger, les filtres doivent avoir le **même vecteur d'état**. Astuce : un état commun
$[p, v, a]$ (9 composantes en 3D) pour tous.

| Modèle | Accélération | Usage |
|---|---|---|
| CV (vitesse constante) | forcée à 0 | ligne droite |
| CA (accélération constante) | constante + jerk aléatoire | poussée constante |
| **Singer** | processus de Markov du 1er ordre | manœuvres de durée $\tau$ |

### Le modèle de Singer

L'accélération « se souvient » d'elle-même pendant environ $\tau$ secondes, puis revient à 0 :

$$\dot{a} = -\frac{1}{\tau}\, a + w \qquad \mathbb{E}[w w^T] = \frac{2\sigma_a^2}{\tau}$$

| $\tau$ | Ce que ça modélise |
|---|---|
| ~1 s | coups de volant brefs |
| 3 à 10 s | virages longs, freinages progressifs |
| $\tau \to \infty$ | modèle CA |
| $\tau \to 0$ | bruit blanc d'accélération : modèle CV |

---

## 4. Ce que l'IMM ne résout pas

* **Un retard reste un retard.** Il faut quelques mesures pour que $\mu$ bascule. Au début d'une manœuvre brusque, l'erreur monte quand même.
* **Un capteur lent limite tout.** Avec une mesure toutes les 0,5 s, aucun modèle ne voit un freinage de 0,3 s.
* **Ne règle pas la sécurité.** Si la cible peut freiner plus fort que le suiveur ne réagit, c'est la distance de suivi et le filtre de sécurité qui comptent, pas l'estimation.

---

## 5. Aide-mémoire

| Question | Réponse |
|---|---|
| Pourquoi l'interaction ? | pour basculer vite d'un modèle à l'autre |
| D'où vient $\mu$ ? | de la vraisemblance de l'innovation de chaque modèle |
| Pourquoi un état commun ? | pour pouvoir mélanger les états |
| Singer, en une phrase ? | une accélération qui se souvient d'elle-même pendant $\tau$ |
| Le terme en plus dans $P$ combiné ? | le désaccord entre modèles |

---

## Application dans un projet réel

Projet [Drone-Follow-Me-Project](https://github.com/NicoC54/Drone-Follow-Me-Project) :

* `follow_me_core/include/follow_me_core/imm.hpp` : `TargetImm` (mélange, `innovationLogLikelihood`, `combined9()`).
* `follow_me_core/include/follow_me_core/ekf_ca.hpp` : état $[p, v, a]$, modèles CV et Singer.
* Retour d'expérience : une première version à deux modèles CV ($q$ = 3 / 40) gardait une covariance honnête, mais restait en retard sur une cible qui s'arrête ou redémarre. D'où le passage à CV + Singer sur un état $[p, v, a]$. Et contre une cible très agressive, le facteur limitant restait la sécurité (distance de suivi), pas l'estimation.
