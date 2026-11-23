# Fiche de Cours : Filtre de sécurité (distance d'arrêt, zone tampon, logique CBF)

Garantir qu'un drone ne s'approche jamais à moins de $d_{min}$ d'un obstacle ou d'une cible,
**quoi que demande** le contrôleur nominal.

---

## 1. Le principe : un filtre séparé, en dernier

```
guidage → contrôle nominal → a_nom → FILTRE DE SÉCURITÉ → a_safe → contrôleur de vol
```

| Pourquoi séparé ? | Pourquoi en dernier ? |
|---|---|
| on peut le vérifier et le tester seul | rien ne peut annuler sa correction après lui |
| le contrôle nominal reste simple | il voit la commande réelle envoyée aux moteurs |

Le filtre modifie la commande **le moins possible** : il n'agit que si elle est dangereuse.

---

## 2. Mécanisme 1 : la limite de vitesse par distance d'arrêt

Un véhicule qui freine à $a_b$ depuis la vitesse $v$ parcourt $v^2 / (2 a_b)$. Pour s'arrêter
avant $d_{min}$, la vitesse de **rapprochement** $v_c$ doit rester sous :

$$v_c \le v_{safe} = \sqrt{2\, a_b\, (d - d_{min})}$$

**Exemple :** $d = 12$ m, $d_{min} = 4$ m, $a_b = 4$ m/s² → $v_{safe} = \sqrt{64} = 8$ m/s.

Si $v_c > v_{safe}$ :
1. on supprime la partie de la commande qui pousse vers la cible ;
2. on ajoute un freinage proportionnel à l'excès : $a \mathrel{+}= k\,(v_c - v_{safe})\,\hat{n}$.

**Cible qui freine aussi :** si la cible peut freiner à $a_t$, le freinage **relatif** utile
n'est que $a_b - a_t$. On l'utilise à la place de $a_b$.

### Le lien avec les CBF (Control Barrier Functions)

Une CBF est une fonction $h(x) \ge 0$ qui définit l'ensemble sûr. La condition
$\dot{h} \ge -\alpha(h)$ garantit qu'on n'en sort jamais. Ici :

$$h = \sqrt{2 a_b (d - d_{min})} - v_c \ge 0$$

On impose la même idée de façon simple et explicite, sans résoudre de programme quadratique (QP).
Une CBF « complète » chercherait la commande la plus proche de $a_{nom}$ qui respecte $\dot{h} \ge -\alpha h$.

---

## 3. Mécanisme 2 : la zone tampon

Dans une couronne de largeur $b$ au-dessus de $d_{min}$ :

$$s = \text{clamp}\!\left(1 - \frac{\text{marge}}{b},\ 0,\ 1\right) \qquad a \mathrel{+}= \big(k_{rep}\, s + k_{damp}\, \max(v_c, 0)\, s\big)\,\hat{n}$$

$s$ vaut 0 au bord de la zone et 1 à $d_{min}$ : la répulsion monte progressivement, sans saut.

---

## 4. Raisonner sur l'estimation, prudemment

Le filtre ne connaît pas la vraie position de la cible, seulement l'**estimation** $\hat{p}_t$
et sa covariance $P$. On réduit donc la distance de $k$ écarts-types **le long de la ligne de
visée** $\hat{n}$ :

$$\sigma_n = \sqrt{\hat{n}^T P\, \hat{n}} \qquad \text{marge} = d - k\,\sigma_n - d_{min}$$

| $k$ | Effet |
|---|---|
| 0 | on fait confiance à l'estimation : dangereux si le filtre est trop confiant |
| 2 à 3 | prudent : la sécurité se renforce automatiquement quand l'estimation se dégrade |

> **Conséquence importante :** la sécurité dépend de la **cohérence** du filtre (NEES). Un
> filtre trop confiant annonce un petit $\sigma_n$, et le filtre de sécurité laisse approcher.

---

## 5. Les limites fondamentales

* **Un filtre réactif ne prévoit pas.** Si la cible freine plus fort que le suiveur, ou fait demi-tour vers lui, aucune réaction instantanée ne suffit. Il faut une **distance de suivi** plus grande, choisie selon l'agilité observée de la cible.
* **Perte de piste.** Sans estimation, on n'a plus rien à filtrer. Il faut garder une **mémoire** de la dernière position connue (élargie avec le temps) et freiner.
* **Le capteur peut se cacher lui-même.** Si le drone s'approche, la cible peut sortir du champ de la caméra ou être masquée par le drone lui-même : la piste se dégrade au pire moment.

---

## 6. Aide-mémoire

| Question | Réponse |
|---|---|
| Où placer le filtre ? | en dernier, juste avant le contrôleur de vol |
| Vitesse de rapprochement maximale ? | $\sqrt{2 a_b (d - d_{min})}$ |
| Cible qui freine ? | utiliser $a_b - a_t$ |
| Pourquoi $k\,\sigma_n$ ? | être prudent quand l'estimation est incertaine |
| Limite d'un filtre réactif ? | ne prévoit pas un demi-tour de la cible |

---

## Application dans un projet réel

Projet [Drone-Follow-Me-Project](https://github.com/NicoC54/Drone-Follow-Me-Project) :

* `follow_me_core/src/controller.cpp` : `SafetyFilter::filter()`, les deux mécanismes, marge de $k\,\sigma$ le long de la visée.
* `follow_me_core/src/mission.cpp` : `followDistance()`, distance de suivi qui grandit avec l'agilité observée.
* Monte-Carlo de 300 vols : aucun vol sous 4 m sur le scénario de référence, et c'est vérifié en CI (50 vols). Avec des manœuvres aléatoires agressives, quelques vols passent encore sous 4 m : c'est la limite du §5 (un filtre réactif ne prévoit pas un demi-tour).
