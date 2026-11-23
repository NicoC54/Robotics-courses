# Fiche de Cours : Mesures retardées et mesures dans le désordre (OOSM)

Une mesure décrit le monde **à l'instant où elle a été prise**, pas à l'instant où elle arrive.
Ignorer cet écart est l'une des premières causes de filtres qui « décrochent » en vrai.

---

## 1. D'où vient le retard ?

| Source | Retard typique |
|---|---|
| Caméra : exposition, rendu, transport, traitement d'image | 30 à 100 ms |
| Radar au sol : balayage, puis liaison de données | 0,1 à 0,5 s |
| GNSS : calcul de la solution | 50 à 200 ms |

**Exemple simple :** une cible à 10 m/s, une image en retard de 80 ms. Si on la fusionne comme
si elle était actuelle, on se trompe de **0,8 m**. Si le drone tourne à 90°/s, la direction de
la caméra a changé de 7° entre la capture et l'arrivée : bien pire.

---

## 2. Règle n°1 : horodater à la capture

Chaque mesure porte l'heure de **capture** (`header.stamp` dans ROS 2), pas l'heure de réception.
Tout le reste en découle.

---

## 3. Règle n°2 : la pose du capteur à l'instant de capture

Pour une caméra embarquée, la mesure n'a de sens qu'avec la **pose de la caméra au même
instant**. Or position du drone et angles de nacelle arrivent sur des flux différents, à des
fréquences différentes.

**Méthode :** un **historique horodaté par flux**, interpolé à l'instant de capture.

```cpp
template <typename T>
class TimeSeries {
 public:
  void add(double t, const T& v);                       // garde quelques secondes
  std::optional<T> at(double t, Lerp lerp) const;       // interpolation entre les 2 voisins
};

// À l'arrivée d'une image stampée t_c :
auto pose   = odom_history.at(t_c, lerpPose);    // position + attitude du drone
auto gimbal = gimbal_history.at(t_c, lerpAngles); // angles de la nacelle
if (!pose || !gimbal) return;                     // t_c hors historique : on ne devine pas
```

> **Piège :** utiliser « le dernier message reçu » de chaque flux. Les flux ont des retards
> différents, on combine alors des instants différents. Symptôme typique : le suivi tient à
> l'arrêt et décroche dès que ça bouge.

---

## 4. Cas simple : les mesures arrivent dans l'ordre

Un seul capteur retardé, retard à peu près constant.

1. Le filtre est gardé **à l'heure de la dernière mesure fusionnée**, $t_f$.
2. Nouvelle mesure stampée $t_c \ge t_f$ : on prédit de $t_f$ à $t_c$, on fusionne, $t_f \leftarrow t_c$.
3. Mesure avec $t_c < t_f$ : on la jette (cas rare avec un seul capteur).
4. Pour la commande, on **prédit une copie** du filtre jusqu'à « maintenant ». On ne modifie pas le filtre lui-même.

```cpp
bool onMeasurement(const Vec3& z, double t_c, ...) {
  if (t_c < t_filter_) { ++dropped_; return false; }
  tracker_.predict(t_c - t_filter_);
  t_filter_ = t_c;
  return tracker_.update(z, ...);
}
Ekf predictedAt(double t) const { Ekf e = tracker_.ekf(); e.predict(t - t_filter_); return e; }
```

---

## 5. Cas difficile : plusieurs capteurs, retards différents (OOSM)

Radar en retard de 0,3 s, caméra en retard de 0,05 s. Une mesure radar arrive alors qu'on a
**déjà** fusionné des images plus récentes qu'elle : c'est une mesure dans le désordre
(Out-Of-Sequence Measurement).

### Les options

| Méthode | Principe | Exact ? | Coût |
|---|---|---|---|
| Jeter la mesure | simple | perte d'information | nul |
| Fusionner « comme si » elle était actuelle | faux | **non**, biais | nul |
| Algorithmes « retrodiction » (Bar-Shalom, A1/B1) | corriger l'état actuel avec une mesure passée | approché | faible |
| **Rejeu (buffer + replay)** | revenir en arrière et tout refaire dans l'ordre | **oui** | moyen |

### Le rejeu : la méthode la plus simple qui soit exacte

On garde, sur quelques secondes, chaque mesure **et une copie de l'état juste après elle**.

```
historique :  m1(t=1.0)  m2(t=1.1)  m3(t=1.2)     + copies de l'état après chacune
arrive :      r(t=1.05)  (en retard)
→ on reprend l'état après m1, on traite r, puis m2, puis m3 : le résultat est le même
  que si tout était arrivé dans l'ordre.
```

```cpp
void add(Entry e) {
  if (history_.empty() || e.t >= history_.back().t) {   // cas normal
    process(state_, e); history_.push_back(e); snapshots_.push_back(state_);
    return;
  }
  size_t k = indexAfter(e.t);                          // première entrée plus récente
  State s = (k == 0) ? base_ : snapshots_[k - 1];      // état juste avant e
  history_.insert(history_.begin() + k, e);
  snapshots_.erase(snapshots_.begin() + k, snapshots_.end());
  for (size_t i = k; i < history_.size(); ++i) { process(s, history_[i]); snapshots_.push_back(s); }
  state_ = s;
}
```

* **Coût :** proportionnel au nombre de mesures rejouées (quelques dizaines). Négligeable pour un EKF de petite taille.
* **Mémoire :** on purge ce qui est plus vieux que le plus grand retard possible.
* **Test unitaire indispensable :** le résultat avec mesures dans le désordre = le résultat avec les mêmes mesures dans l'ordre.

---

## 6. Aide-mémoire

| Question | Réponse |
|---|---|
| Quel horodatage pour une mesure ? | l'instant de capture |
| Quelle pose de capteur ? | interpolée à l'instant de capture, flux par flux |
| Ce que la commande utilise ? | une copie du filtre prédite à « maintenant » |
| Méthode exacte la plus simple pour l'OOSM ? | buffer + rejeu |
| Comment le tester ? | dans le désordre = dans l'ordre |

---

## Application dans un projet réel

Projet [Drone-Follow-Me-Project](https://github.com/NicoC54/Drone-Follow-Me-Project) :

* `follow_me_core/include/follow_me_core/time_series.hpp` : historique interpolé.
* `follow_me_core/src/timed_tracker.cpp` : cas simple (caméra seule).
* `follow_me_core/src/fusion_tracker.cpp` : `add()`, rejeu exact radar (0,3 s de retard) + caméra.
* Test `LateRadarPlotsAreFusedExactlyByReplay` dans `test/test_fusion.cpp`.
