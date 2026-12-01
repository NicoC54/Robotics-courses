# Fiche de Cours : réglage fréquentiel d'un PID (marges, retard, compensation de pôles)

**Notations :** `e` entrée (consigne), `s` sortie, `ε = e − s` erreur, `u` commande, `d` perturbation, `p` variable de Laplace.
Dans un énoncé anglais, `s` est la variable de Laplace. Utiliser alors `r` (consigne), `y` (sortie), `e` (erreur).

```
 e ──(+)──► ε ──► [ R(p) ] ──u──► [ G(p) ] ──┬──► s
     (−)         correcteur         système  │
      └──────────────────────────────────────┘
```
G est imposé. On conçoit R.

---

## 1. Les formules

| Quoi | Formule |
|---|---|
| boucle ouverte | `L = R·G` (retour égal à 1) |
| boucle fermée (Black) | `S/E = L / (1 + L)` |
| erreur | `ε/E = 1 / (1 + L)` |
| perturbation à l'entrée du système | `S/D = G / (1 + L)` |
| avec un capteur H sur le retour | `L = R·G·H` et `S/E = R·G / (1 + R·G·H)` |

- **Boucle ouverte** : pour **régler** (coupure, marges).
- **Boucle fermée** : pour savoir **ce que fait le système** (stabilité, temps de réponse, erreur).

---

## 2. Lire G

| À lire | Comment | Ce que ça dit |
|---|---|---|
| pôles | racines du dénominateur | stable si **toutes les parties réelles sont strictement négatives** |
| constantes de temps | forme `(1 + T·p)`, pôle en `−1/T` | vitesse du système |
| gain statique | `G(0)`, s'il est fini | valeur finale pour une entrée constante (système stable) |
| intégrateur | un pôle en `p = 0` | change l'étude de l'erreur |
| zéros, retard | numérateur, `exp(−τp)` | peuvent compliquer le réglage |

**Premier ordre** `K / (1 + T·p)` : 63 % de la valeur finale à `T`, `tr 5 % ≈ 3T`.
**Deux pôles réels** dont un nettement plus lent : `tr 5 % ≈ 3 × T_max` (ordre de grandeur).

---

## 3. Le PID

```
R(p) = Kp + Ki/p + Kd·p = (Kd·p² + Kp·p + Ki) / p        (si Ki non nul)
```
Un PID idéal complet a **un intégrateur et deux zéros**.

| Terme | Apport | Coût |
|---|---|---|
| P | réactivité | seul, peut laisser une erreur |
| I | précision en régime établi | retire jusqu'à 90° de phase, windup |
| D | ajoute de la phase, peut amortir | amplifie le bruit |

| Correcteur | Compensation possible (en gardant l'intégrateur) |
|---|---|
| I | aucun pôle |
| PI | un pôle réel stable |
| PID | deux pôles stables (avec des gains réels) |

---

## 4. L'erreur statique

**Théorème de la valeur finale**, valable si l'erreur converge (ici : boucle fermée stable) :
```
ε(∞) = lim (p→0) de p·ε(p)
```

| Entrée | E(p) | Erreur |
|---|---|---|
| échelon unité | `1/p` | `1 / (1 + L(0))` |
| rampe unité | `1/p²` | `1 / lim p·L(p)` |

| Intégrateurs dans L | Échelon | Rampe |
|---|---|---|
| 0 | erreur finie | erreur qui grandit sans limite |
| 1 | **0** | erreur finie |
| 2 | 0 | 0 |

**Raisonnement :** je veux une erreur nulle sur un échelon, donc `L(p)` doit tendre vers l'infini quand `p → 0`.

**Piège :** si **G a déjà un intégrateur**, un P peut suffire à annuler l'erreur de **consigne**. Une perturbation constante **à l'entrée de G** laisse pourtant une erreur : il faut alors un intégrateur **dans R**.

---

## 5. Coupure et marges

**Coupure :** `abs(L(jωc)) = 1`, soit 0 dB. Elle renseigne sur la rapidité.

| Marge | 1) Trouver la pulsation | 2) Calculer |
|---|---|---|
| **de phase** | `abs(L(jωc)) = 1` | `PM = 180° + arg L(jωc)` |
| **de gain** | `arg L(jω180) = −180°` | `GM = 1 / abs(L(jω180))` |

En décibels : `GM_dB = −20·log10(abs(L(jω180)))`.

**Repères :** PM de 45° à 60° au moins, GM d'au moins 2 (6 dB). Annoncer et justifier son choix.

**Limite :** ces lectures valent pour les boucles simples (boucle ouverte sans pôle instable, une seule coupure, comportement régulier). Sinon, utiliser le critère de Nyquist.

**Outils de calcul** (pour a et b positifs) :

| Bloc en `p = jω` | Module | Phase |
|---|---|---|
| gain K > 0 | K | 0 |
| `1/p` | `1/ω` | −90° |
| `p` | ω | +90° |
| `1 + T·p` | `√(1 + (ωT)²)` | `+atan(ωT)` |
| `1/(1 + T·p)` | `1/√(1 + (ωT)²)` | `−atan(ωT)` |
| `exp(−τp)` | **1** | `−ωτ` (radians) |
| `a + jb` | `√(a² + b²)` | selon le quadrant |

Les modules se **multiplient**, les phases s'**additionnent**.

---

## 6. Le retard

Il ne change **ni le module ni ωc**. Il retire `ωτ` radians de phase, donc réduit la marge de phase. Plus la boucle est rapide, plus il coûte.

Pour `L = K·exp(−τp) / p`, avec K > 0 :

| Quoi | Formule (radians) |
|---|---|
| coupure | `ωc = K` |
| marge de phase | `PM = π/2 − K·τ` |
| gain maximal pour une marge voulue `PM_min` | `K ≤ (π/2 − PM_min) / τ` |
| pulsation à −180° | `ω180 = π / (2τ)` |
| marge de gain | `GM = ω180 / K` |
| limite de stabilité | `K < π / (2τ)` |

---

## 7. La compensation de pôles

**Principe :** les zéros de R reprennent les pôles de G.
**Intérêt :** L devient simple et la phase perdue à cause de ces pôles est compensée.
Pour `L = K/p` sans retard : `ωc = K`, `PM = 90°`, `S/E = 1/(1 + p/K)`, `tr 5 % ≈ 3/K`.

**Règles et limites :**
- Ne **jamais** compenser un pôle instable. Être prudent avec les pôles peu amortis.
- Les pôles compensés restent visibles dans `G/(1+L)` : une perturbation à l'entrée peut être rejetée **lentement**.
- La compensation réelle est approximative (modèle imparfait).
- Compenser est **un choix**, pas une obligation.
- Plus de deux pôles : on peut compenser les deux plus lents si les autres sont **nettement au-delà de ωc**, puis vérifier les marges avec eux. Sinon, ralentir, régler autrement ou prendre un correcteur plus complexe.

---

## 8. La méthode générale

| Étape | Je fais | Pour |
|---|---|---|
| 0 | je lis **tout** l'énoncé | une question peut aider une autre |
| 1 | j'analyse G | savoir ce qu'il faut corriger |
| 2 | je traduis chaque exigence en maths | savoir quelle équation écrire |
| 3 | exigence de précision | décider s'il faut une intégrale |
| 4 | je choisis la **forme** de R | simplifier et obtenir de la phase |
| 5 | exigence de coupure ou de marge | trouver le **gain** |
| 6 | j'identifie les gains | donner Kp, Ki, Kd |
| 7 | je vérifie la **boucle fermée** et les marges | valider, y compris le théorème de la valeur finale |
| 8 | je critique ma solution | passer au système réel |

| L'énoncé dit | J'écris |
|---|---|
| erreur nulle sur un échelon | intégrateur dans L, boucle fermée stable |
| coupure à ω₀ | `abs(L(jω₀)) = 1` |
| marge de phase d'au moins X | `180° + arg L(jωc) ≥ X` |
| retard τ | `L × exp(−τp)` |
| sans dépassement | viser une boucle fermée de type premier ordre, ou assez amortie |

**À retenir :** l'intégrateur pour la précision, les zéros pour la forme, le gain pour la rapidité.

---

## 9. Implémentation

| Problème | Conséquence | Remède |
|---|---|---|
| dérivée idéale | irréalisable, bruit amplifié | `Kd·p / (1 + Tf·p)` |
| saturation (position et vitesse de l'actionneur) | windup, dépassement | limites et anti-windup |
| échelon de consigne | pic de la dérivée | dérivée sur la mesure |
| calcul toutes les `Te` | retard d'environ `Te/2` (maintien), plus le calcul | discrétisation (ex. Tustin `p = (2/Te)(z−1)/(z+1)`), période adaptée |
| modèle valable à un seul point de vol | réglage dégradé ailleurs | gain scheduling, tests de robustesse |
| compensation | perturbations rejetées lentement | vérifier `G/(1+L)`, autre réglage si besoin |
| activation de l'autopilote | saut de commande | transfert sans à-coup |
| écart avec le réel | risque en vol | simulation, HIL, essais progressifs |

Après le filtre et les retards ajoutés : **revérifier les marges**.

---

## 10. Les erreurs à éviter

- Confondre `K` (ou μ, gain global) et `Kp`.
- Croire qu'un **P** seul annule l'erreur quand L n'a pas d'intégrateur : il faut le terme **I** (`Ki ≠ 0`).
- Utiliser le théorème de la valeur finale sans la condition de stabilité.
- Appliquer le théorème à la sortie et comparer à 0 : la sortie doit être comparée à la **consigne**.
- Mettre `j` au carré dans un module : `abs(a + jb) = √(a² + b²)`.
- Mélanger degrés et radians.
- Garder une valeur de ωc imposée plus tôt quand la question ne l'impose plus.
- Confondre marge de phase (on part du module) et marge de gain (on part de la phase).
- Croire qu'un intégrateur rend forcément instable.

---

## 11. Auto-test (sans regarder la fiche)

1. Quand faut-il un intégrateur dans le correcteur ?
2. Que faut-il vérifier pour que cette conclusion soit valable ?
3. Pourquoi compenser des pôles, et dans quel cas en a-t-on le droit ?
4. D'où vient l'équation qui donne μ ?
5. Quel est l'effet d'un retard sur le module, la phase, ωc et les marges ?
6. Comment trouve-t-on une marge de gain ?
7. Pourquoi une perturbation reste-t-elle lente après compensation ?
8. Cite quatre points d'implémentation, avec leur remède.
9. Que se passe-t-il pour le gain maximal si le retard double ?
10. Variante : que fais-tu si G a un pôle instable ?
