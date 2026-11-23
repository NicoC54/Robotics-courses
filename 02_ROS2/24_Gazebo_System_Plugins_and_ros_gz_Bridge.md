# Fiche de Cours : Gazebo (gz-sim) : plugins système et pont ROS 2 (`ros_gz_bridge`)

Comment faire tourner du code **dans** la boucle physique de Gazebo (Harmonic, gz-sim 8), et
comment le relier aux nœuds ROS 2.

---

## 1. Pourquoi un plugin plutôt qu'un nœud ?

| | Nœud ROS 2 | Plugin système Gazebo |
|---|---|---|
| S'exécute | dans son propre processus | **dans** la boucle physique, à chaque pas |
| Cadence | timer, dépend de la charge CPU | exactement celle de la physique (ex. 500 Hz) |
| Latence | transport + ordonnancement | nulle |
| Usage typique | perception, estimation, guidage | **contrôleur de vol**, moteurs, capteurs simulés |

**Exemple concret :** avec l'interface graphique, des nœuds ROS ont été vus bloqués 100 ms. Une
boucle d'attitude à 500 Hz qui saute 50 pas fait tomber le drone. Dans un plugin, elle ne peut
pas prendre de retard : la simulation l'attend.

---

## 2. L'anatomie d'un plugin système

```cpp
#include <gz/sim/System.hh>
#include <gz/plugin/Register.hh>

class FlightController : public gz::sim::System,
                         public gz::sim::ISystemConfigure,
                         public gz::sim::ISystemPreUpdate {
 public:
  // Une fois, au chargement : lire le SDF, trouver le lien, créer les topics.
  void Configure(const gz::sim::Entity& entity, const std::shared_ptr<const sdf::Element>& sdf,
                 gz::sim::EntityComponentManager& ecm, gz::sim::EventManager&) override {
    gz::sim::Model model(entity);
    link_ = gz::sim::Link(model.LinkByName(ecm, "base_link"));
    link_.EnableVelocityChecks(ecm, true);            // sinon WorldLinearVelocity est vide
    node_.Subscribe("/model/follower/fc/setpoint", &FlightController::onSetpoint, this);
  }
  // À chaque pas, AVANT l'intégration : lire l'état, calculer, appliquer des forces.
  void PreUpdate(const gz::sim::UpdateInfo& info, gz::sim::EntityComponentManager& ecm) override {
    if (info.paused) return;
    const double dt = std::chrono::duration<double>(info.dt).count();
    auto pose = link_.WorldPose(ecm);
    // ... capteurs → estimation → contrôle → forces des rotors ...
    link_.AddWorldWrench(ecm, force, torque);
  }
};
GZ_ADD_PLUGIN(FlightController, gz::sim::System,
              FlightController::ISystemConfigure, FlightController::ISystemPreUpdate)
```

| Interface | Quand | Pour quoi |
|---|---|---|
| `ISystemConfigure` | au chargement | lire les paramètres, initialiser |
| `ISystemPreUpdate` | avant chaque pas physique | **appliquer des commandes et des forces** |
| `ISystemUpdate` | pendant | rarement utilisé |
| `ISystemPostUpdate` | après (lecture seule) | publier des mesures, journaliser |

### Le déclarer dans le monde (SDF)

```xml
<model name="follower">
  ...
  <plugin filename="follow_me_flight_controller" name="follow_me_gazebo::FlightController">
    <link_name>base_link</link_name>
    <setpoint_topic>/model/follower/fc/setpoint</setpoint_topic>
  </plugin>
</model>
```

Gazebo cherche la bibliothèque dans `GZ_SIM_SYSTEM_PLUGIN_PATH`. Dans un paquet colcon, un
fichier *hook* (`.dsv`) ajoute le dossier à cette variable au moment du `source install/setup.bash`.

---

## 3. Le transport Gazebo n'est pas ROS

Gazebo a son propre système de messages (`gz-transport`, types `gz.msgs.*`). Les nœuds ROS 2 ne
le voient pas directement. Le **pont** fait la traduction.

### `ros_gz_bridge` avec un fichier YAML

```yaml
- ros_topic_name: /clock
  gz_topic_name: /clock
  ros_type_name: rosgraph_msgs/msg/Clock
  gz_type_name: gz.msgs.Clock
  direction: GZ_TO_ROS
- ros_topic_name: /follower/fc/accel_yaw_setpoint
  gz_topic_name: /model/follower/fc/setpoint
  ros_type_name: geometry_msgs/msg/Twist
  gz_type_name: gz.msgs.Twist
  direction: ROS_TO_GZ
```

| Piège | Conséquence | Remède |
|---|---|---|
| Oublier de ponter `/clock` | les nœuds tournent en temps mur | ponter `/clock` + `use_sim_time: true` partout |
| Mauvais type `gz.msgs` | le pont démarre mais rien ne passe | vérifier avec `gz topic -i -t <topic>` |
| Détourner un type (ex. `Twist` pour accélération + cap) | pratique mais implicite | **documenter la convention** dans le YAML |
| Images à haute fréquence | latence et copies | réduire la résolution, ou `ros_gz_image` |

---

## 4. Vérité terrain et estimation : séparer les deux

Gazebo connaît la **vraie** pose de chaque objet. Tentation : la donner directement aux nœuds.
C'est faux et flatteur : les résultats ne disent rien du système réel.

| Topic | Contenu | Qui a le droit de le lire |
|---|---|---|
| `/x/odom_truth` | vérité Gazebo (`OdometryPublisher`) | **seulement** le nœud de métriques |
| `/x/odom` | **estimation** de navigation publiée par le plugin | tout le reste |

---

## 5. Commandes utiles

```bash
gz sim -r monde.sdf                 # lancer (-r : démarrer la physique)
gz sim -s -r --headless-rendering   # sans interface (CI, enregistrement)
gz topic -l                         # lister les topics Gazebo
gz topic -e -t /model/follower/fc/status   # afficher un topic
ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:=bridge.yaml
```

---

## 6. Aide-mémoire

| Question | Réponse |
|---|---|
| Pourquoi un plugin pour le contrôleur de vol ? | il tourne à chaque pas physique, il ne peut pas prendre de retard |
| Où appliquer les forces ? | dans `PreUpdate` |
| Comment Gazebo trouve le plugin ? | `GZ_SIM_SYSTEM_PLUGIN_PATH` (hook colcon) |
| Rôle du pont ? | traduire `gz.msgs` ↔ messages ROS 2 |
| Erreur la plus courante ? | oublier `/clock` et `use_sim_time` |

---

## Application dans un projet réel

Projet [Drone-Follow-Me-Project](https://github.com/NicoC54/Drone-Follow-Me-Project) :

* `follow_me_gazebo/src/flight_controller.cpp` : capteurs simulés → ESKF → contrôle d'attitude → moteurs → forces, à 500 Hz.
* `follow_me_gazebo/config/bridge.yaml` : le pont, avec la convention « `Twist` = accélération + cap » documentée.
* `follow_me_gazebo/hooks/follow_me_gazebo.dsv.in` : ajoute le plugin au chemin de Gazebo.
