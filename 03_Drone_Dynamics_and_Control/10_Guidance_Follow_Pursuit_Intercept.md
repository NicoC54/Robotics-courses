# Fiche de Cours : Guidage (suivi, poursuite, point d'interception prédit)

Le guidage répond à **« où dois-je aller ? »**. Il transforme l'estimation de la cible en
consigne (position + vitesse) pour le contrôle. C'est le « G » de GNC (fiche 06).

---

## 1. Les trois familles

| Loi | Consigne | Avantage | Défaut |
|---|---|---|---|
| **Point de suivi** | un point fixe dans le repère de la cible | simple, stable | suppose qu'on est déjà proche |
| **Poursuite pure** | voler vers la position **actuelle** de la cible | robuste | arrive toujours par derrière, trajectoire courbe, lente |
| **Point d'interception prédit (PIP)** | voler vers l'endroit où la cible **sera** | trajectoire droite, rapide | dépend de l'estimation de vitesse |
| (Navigation proportionnelle) | tourner proportionnellement à la rotation de la ligne de visée | référence des missiles | vise l'impact, pas un rendez-vous doux |

---

## 2. Le point de suivi

$$p_{des} = p_t - d\,\hat{u} + h\,\hat{z} \qquad v_{des} = v_t$$

* $\hat{u}$ : direction horizontale de la vitesse de la cible (« derrière » = $-\hat{u}$).
* $d$ : distance de suivi, $h$ : décalage vertical.
* $v_{des} = v_t$ est l'**anticipation** (feed-forward) : on ne corrige pas seulement l'erreur, on suit le mouvement.

### Le piège de la cible à l'arrêt

À l'arrêt, la direction de la vitesse est **du bruit**. « Derrière » saute d'un côté à l'autre
et le suiveur fait des allers-retours.

**Solution :** mélanger progressivement deux directions selon la vitesse $V = \|v_t\|$.

$$\hat{u} = \text{mélange}\big(\text{direction suiveur} \to \text{cible},\ \hat{v}_t;\ \alpha(V)\big)$$

avec $\alpha$ qui passe de 0 à 1 entre deux seuils de vitesse, et un **filtre** sur l'angle
obtenu. Une bascule tout-ou-rien crée des sauts de consigne et sature la commande.

---

## 3. Le point d'interception prédit (PIP)

Hypothèse : la cible garde sa vitesse $v_t$, le suiveur vole en ligne droite à la vitesse $V$.
On cherche le temps $\tau$ tel que les deux se rencontrent :

$$\| p_t + v_t \tau + o - p_f \| = V \tau$$

($o$ = décalage du point de rendez-vous, par exemple derrière et sous la cible.)

Avec $r = p_t + o - p_f$, on élève au carré :

$$(\|v_t\|^2 - V^2)\,\tau^2 + 2\,(r \cdot v_t)\,\tau + \|r\|^2 = 0$$

| Cas | Solution |
|---|---|
| $V > \|v_t\|$ (on est plus rapide) | toujours une racine positive : on prend la plus petite |
| $V < \|v_t\|$ et la cible s'éloigne | pas de solution : **repli en poursuite pure** |
| $\|v_t\|^2 = V^2$ | équation du 1er degré, $\tau = -\|r\|^2 / (2\,r \cdot v_t)$ si positif |

Puis $p_{aim} = p_t + v_t \tau + o$ et $v_{des} = V \cdot (p_{aim} - p_f) / \|p_{aim} - p_f\|$.

**Exemple simple (1D) :** cible à 100 m qui s'éloigne à 5 m/s, suiveur à 15 m/s.
$\tau = 100 / (15 - 5) = 10$ s. Point visé : 150 m.

> **Le PIP amplifie les erreurs de vitesse.** Une erreur de 1 m/s sur $v_t$ et $\tau = 10$ s
> déplacent le point visé de 10 m. Il faut **filtrer la consigne** (sinon le drone s'incline
> en permanence pour suivre le point qui bouge) et recalculer à chaque pas.

---

## 4. Enchaîner les lois : la mission en phases

Une seule loi ne convient pas à toutes les distances.

| Phase | Loi | Vitesse |
|---|---|---|
| ATTENTE | pas de piste : maintien en position | 0 |
| MI-PARCOURS | PIP, guidé par un capteur longue portée (radar) | rapide |
| PASSAGE DE RELAIS | approche lente, le capteur fin (caméra) cherche la cible | lente |
| SUIVI | point de suivi, guidé par la caméra | celle de la cible |
| PERDU | maintien, puis retour à la recherche | 0 |

**Le changement de phase est un moment dangereux :** la consigne saute, la commande aussi.
Remède : **transfert sans à-coup** (bumpless transfer). La commande de vitesse part de sa valeur
précédente et rejoint la nouvelle loi avec une constante de temps. Exception : on ne retarde
**jamais** un freinage vers la cible.

---

## 5. Aide-mémoire

| Question | Réponse |
|---|---|
| Pourquoi $v_{des} = v_t$ ? | anticipation : sans elle, l'erreur reste non nulle en régime établi |
| Que faire d'une cible à l'arrêt ? | mélanger progressivement les directions, et filtrer |
| Équation du PIP ? | $\|p_t + v_t\tau + o - p_f\| = V\tau$, du 2e degré en $\tau$ |
| Pas de solution ? | poursuite pure |
| Pourquoi filtrer la consigne du PIP ? | l'erreur de vitesse est multipliée par $\tau$ |

---

## Application dans un projet réel

Projet [Drone-Follow-Me-Project](https://github.com/NicoC54/Drone-Follow-Me-Project) :

* `follow_me_core/src/guidance.cpp` : point de suivi avec mélange et filtre de direction.
* `follow_me_core/src/mission.cpp` : `predictedIntercept()` (PIP + repli en poursuite), machine à états de la mission, transfert sans à-coup.
* Le premier bug du projet : une bascule tout-ou-rien de la direction « derrière » saturait la commande en permanence.
