# Fiche de Cours : Valider un code robotique (tests GoogleTest, simulation hors-ROS, Monte-Carlo, CI)

« Ça marche sur ma simulation » ne prouve rien. Cette fiche donne une méthode pour **démontrer**
qu'un algorithme fonctionne, et pour s'apercevoir tout de suite quand une modification le casse.

---

## 1. La pyramide de validation

| Niveau | Quoi | Durée | Ce que ça prouve |
|---|---|---|---|
| **Test unitaire** | une fonction, des entrées choisies | ms | la brique fait ce qu'elle dit |
| **Simulation hors-ROS** | toute la boucle, sans ROS ni moteur 3D | ~0,1 s par vol | les briques marchent ensemble |
| **Monte-Carlo** | des centaines de vols tirés au hasard | minutes | une **statistique**, pas un cas chanceux |
| **Simulation complète** (Gazebo + ROS) | vraies images, vrais délais | minutes par vol | l'intégration, le temps réel |
| Vol réel | - | - | tout le reste |

**Règle d'architecture qui rend tout possible :** le cœur algorithmique **ne dépend pas de ROS**.
Une bibliothèque C++ pure (Eigen seulement), et des nœuds ROS fins qui l'appellent.

---

## 2. Tests unitaires avec GoogleTest

### Dans un paquet ament (CMake)

```cmake
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_core test/test_core.cpp)
  target_link_libraries(test_core ${PROJECT_NAME})
endif()
```

```bash
colcon test --packages-select mon_paquet && colcon test-result --verbose
```

### Les tests qui valent le plus en estimation / contrôle

| Test | Pourquoi |
|---|---|
| **Jacobienne = différences finies** | une erreur de signe dans $H$ fait diverger l'EKF sans message d'erreur |
| **Aller-retour** (projection puis rétroprojection) | vérifie deux fonctions d'un coup |
| **Propriété physique** (chute libre moteurs coupés, vol stationnaire équilibré) | vérifie le modèle avec un cas dont on connaît la réponse |
| **Équivalence** (mesures dans le désordre = dans l'ordre) | prouve un algorithme exact |
| **Régression d'un bug** (le scénario qui l'a révélé) | il ne reviendra pas |
| **Cohérence** (NEES moyen ≈ dimension de l'état) | le filtre dit la vérité sur son incertitude |

```cpp
TEST(Camera, JacobianMatchesFiniteDifferences) {
  const Vec3 p(10, 2, 1); const double eps = 1e-6;
  const Mat3 H = cam.jacobianPos(cam.toCamera(p, c, R), R);
  for (int i = 0; i < 3; ++i) {
    Vec3 dp = Vec3::Zero(); dp(i) = eps;
    const Vec3 num = (h(p + dp) - h(p - dp)) / (2 * eps);
    EXPECT_NEAR((H.col(i) - num).norm(), 0.0, 1e-4);
  }
}
```

> **Piège : le seuil arbitraire.** `EXPECT_LT(erreur, 0.5)` choisi parce que « ça passe » ne
> prouve rien. Un seuil doit venir d'un calcul (3σ attendu, tolérance numérique) ou d'une
> exigence.

---

## 3. Le Monte-Carlo : passer d'un vol à une statistique

1. Tirer au hasard, à partir d'une **graine** : vent, trajectoire de la cible, taille, bruits.
2. Lancer $N$ vols (hors-ROS : 300 vols en moins d'une minute).
3. Mesurer, pour chaque vol : succès, distance minimale, erreur moyenne, NEES.
4. Résumer : taux de succès, **pire cas**, percentiles.

| Bonne pratique | Pourquoi |
|---|---|
| Une graine par vol, enregistrée | rejouer **exactement** le vol n°278 qui a échoué |
| Regarder le pire cas, pas la moyenne | la sécurité se joue sur le pire vol |
| Ne pas choisir le vol montré | montrer un vol « moyen » ou le pire, pas le plus beau (biais de sélection) |
| Combien de vols ? | 0 échec sur $N$ vols → taux d'échec < $3/N$ à 95 % (« règle de trois ») |

**Exemple :** 0 violation sur 300 vols → taux de violation < 1 % à 95 % de confiance. Pas « jamais ».

---

## 4. L'intégration continue (CI)

À chaque `push`, une machine propre recompile tout et lance les tests.

```yaml
# .github/workflows/ci.yml (extrait)
jobs:
  ros2:
    runs-on: ubuntu-24.04
    container: ros:jazzy-ros-base
    steps:
      - uses: actions/checkout@v4
      - run: rosdep update && rosdep install --from-paths src --ignore-src -y
      - run: source /opt/ros/jazzy/setup.bash && colcon build && colcon test && colcon test-result --verbose
      - run: ./build/pkg/offline_sim --montecarlo 50 --seed 7   # + script qui échoue si un vol viole la sécurité
```

* **`rosdep` + `package.xml`** : les dépendances sont déclarées, pas installées à la main.
* **Un Monte-Carlo court dans la CI** : un test de non-régression **système**, pas seulement unitaire.

---

## 5. La méthode de diagnostic : comparer à la vérité

En simulation, la vérité est connue. Quand un résultat est mauvais :

1. **Symptôme** mesuré (pas ressenti).
2. **Hypothèses**, plusieurs.
3. **Mesure** qui les départage : projeter la vraie cible dans l'image, comparer l'estimation à la vérité, axe par axe.
4. **Cause**, puis **correction**, puis **test** qui la verrouille.

---

## 6. Aide-mémoire

| Question | Réponse |
|---|---|
| Premier test d'un EKF ? | Jacobienne contre différences finies |
| Pourquoi un cœur sans ROS ? | tests rapides, simulation hors-ROS, Monte-Carlo |
| 0 échec sur 300 vols ? | taux < 1 % à 95 %, pas « jamais » |
| Rejouer un vol raté ? | graine enregistrée |
| Monte-Carlo en CI ? | non-régression au niveau du système |

---

## Application dans un projet réel

Projet [Drone-Follow-Me-Project](https://github.com/NicoC54/Drone-Follow-Me-Project) :

* `follow_me_core/test/*.cpp` : tests GoogleTest (caméra, EKF, quadrirotor, navigation, radar, fusion, mission).
* `follow_me_core/src/offline_sim_main.cpp` : `--montecarlo N`, `--mc-run I` (rejouer un vol), `--set clé=valeur`.
* `.github/workflows/ci.yml` : tests Python + C++, puis Monte-Carlo de 50 vols qui échoue si un vol passe sous 4 m.
