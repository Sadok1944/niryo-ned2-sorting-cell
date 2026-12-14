# Niryo Ned2 – Cellule de tri par vision

**Simulation Gazebo + mode robot réel · ROS Noetic · Python · application Tkinter**

*English version: [README.md](README.md)*

![Application et Gazebo](docs/images/demo.png)

## 1. Fonctionnement

Des cubes (rouge, vert, bleu) arrivent sur un convoyeur. Quand un cube atteint le capteur IR, le convoyeur s'arrête, la **caméra du
poignet** d'un **Niryo Ned2** mesure sa couleur, sa position et son orientation, puis le robot le saisit et le dépose dans une
**grille 3×3**, en piles de 4 cubes maximum. Les couleurs non demandées passent le capteur et l'opérateur les retire.
Le tout est piloté par une **application de bureau**, en simulation (Gazebo) ou avec le robot réel.

## 2. Fonctions

- Vue caméra en direct, état de la machine à états, journal, compteurs par couleur.
- Choix des couleurs à trier ; les autres passent sur le convoyeur.
- Case de dépôt par couleur, **piles de 4 cubes maximum**, passage automatique à la case libre suivante, **piles multicolores** en option.
- Vitesse du robot (10 / 30 / 50 %), **START / STOP / Reset / Ouvrir la pince**.
- **Test à blanc** : le mouvement complet sans cube à 10 %, pour vérifier l'espace de travail.
- **Simulation** : un bouton lance Gazebo, construit la scène et démarre le moteur ; des boutons créent un cube neuf à l'entrée du convoyeur.
- **Robot réel** : recherche sur le réseau, test de connexion, convoyeur et capteur IR réels via les ports du robot, flux caméra réel.
- **Banc de tests automatique** : 26 vérifications, environ 30 minutes, une seule commande.

## 3. Organisation des fichiers

| Fichier | Rôle |
|---|---|
| `app/sorting_gui.py` | Application de bureau (Tkinter). Envoie des commandes JSON au moteur et affiche son état. Sans OpenCV. La fenêtre, les polices, l'image caméra et la grille suivent la taille de la fenêtre. |
| `app/app_station.py` | **Moteur** (machine à états). Reçoit les commandes sur `/app/command`, publie son état sur `/app/state` et une image caméra réduite sur `/app/camera`, pilote le convoyeur, décide saisie / passage, mémorise les piles et les compteurs. Lance un processus `belt_pick_real.py` par cube. |
| `app/start_app.sh` | Lanceur utilisé par l'icône (charge ROS, lance l'interface, journal dans `~/niryo_diag/app_gui_log.txt`). |
| `station/belt_pick_real.py` | **Saisie et dépôt d'un cube** : pose d'observation, détection caméra, calcul de pose, choix de l'IK, approche, prise, levage, transport, dépôt, vérification. Sert aussi au test à blanc. |
| `station/conveyor_api.py` | Mêmes appels convoyeur en simulation (`SimConveyor`) et sur le robot réel (`RealConveyor`, wrapper Niryo, IR sur `DI5`). |
| `station/conveyor_sim.py` | **Simulation uniquement** : déplace les cubes sur le convoyeur dans Gazebo et simule le capteur IR. |
| `station/grasp_assist.py` | **Simulation uniquement** : maintient le cube au milieu des mors quand la pince est fermée dessus (voir §8.3). Jamais lancé en mode robot réel. |
| `station/setup_scene.sh` | Reconstruit la scène Gazebo après chaque démarrage (convoyeur, cubes d'origine déplacés dans le bac opérateur, vérifications). |
| `vision/detector.py` | Seuils HSV des couleurs utilisés par la détection. |
| `description/niryo_ned2_gripper1_n_camera_fixed.urdf.xacro` | Copie de la description du Ned2 avec le **montage de la pince corrigé** et des **patins souples** (voir §8). |
| `launch/sim_real_gripper.launch` | Lance la simulation Niryo et recharge la description du robot depuis la copie corrigée. |
| `models/niryo_conveyor/` | Modèle Gazebo du convoyeur (712 × 225 × 60 mm, comme le convoyeur Niryo). |
| `app/app_test2.py`, `app/app_test3.py`, `station/stack_test.py` | Tests unitaires (tri avec couleur ignorée, chemin caméra « réel », pile de 3 niveaux). |
| `tests/run_all_tests.py` | Lance automatiquement tous les tests (§11). |
| `data/frames/` | Images de diagnostic écrites à l'exécution (non versionnées). |

## 4. Prérequis

### 4.1 Système (versions testées)

| Élément | Version |
|---|---|
| Système | Ubuntu 20.04.6 LTS, noyau 5.15 (une VM VirtualBox 7.2 sous Windows 11 fonctionne) |
| ROS | Noetic (desktop-full), rospy 1.17.4 |
| Gazebo | 11.15.1 |
| MoveIt | 1.1.16 (`ros-noetic-moveit`) |
| Python | 3.8.10 (Tkinter 8.6) |
| Disque / RAM | environ 10 Go libres, 8 Go de RAM conseillés |

### 4.2 Paquets

```bash
sudo apt install python3-pip python3-tk ros-noetic-moveit git curl
pip3 install numpy==1.24.4 opencv-python==4.11.0.86
```
- `python3-tk` est nécessaire pour l'application de bureau.
- Les autres modules Python (`rospy`, `tf`, `gazebo_msgs`, `sensor_msgs`, `std_msgs`, `actionlib_msgs`, `rosgraph`, `rosnode`,
  `rosservice`) sont fournis par ROS Noetic et ned_ros.
- Aucune autre bibliothèque pour l'interface (pas de PySide/Qt).

### 4.3 Niryo ned_ros (non inclus dans ce dépôt)

Le modèle du robot, ses pilotes et la simulation Gazebo viennent du dépôt officiel de Niryo (il appartient à Niryo, il n'est pas copié ici) :
<https://github.com/NiryoRobotics/ned_ros> – testé avec la branche `master`, commit `a9f54963b81f4ac094335b3f96b0e4fa727b8b74` (01/07/2026, tag `v5.8.3`).

Il doit être compilé dans `~/catkin_ws_niryo` pour que `~/catkin_ws_niryo/install/setup.bash` existe. Exemple (suivre les
instructions de Niryo pour la compilation exacte de votre version) :
```bash
source /opt/ros/noetic/setup.bash
mkdir -p ~/catkin_ws_niryo/src && cd ~/catkin_ws_niryo/src
git clone https://github.com/NiryoRobotics/ned_ros.git
cd ned_ros && git checkout a9f54963b81f4ac094335b3f96b0e4fa727b8b74
cd ~/catkin_ws_niryo && rosdep install --from-paths src --ignore-src -r -y
catkin_make install      # disposition testée : build/, devel/, install/
```
**ned_ros n'est jamais modifié par ce projet** : toutes les modifications sont dans des copies de ce dépôt.

## 5. Installation

```bash
git clone <URL de ce dépôt> ~/niryo_vision_project      # ce chemin exact est utilisé par les scripts
chmod +x ~/niryo_vision_project/app/start_app.sh
mkdir -p ~/niryo_diag                                    # journaux
```

Icône de bureau (facultatif) : fichier `~/.local/share/applications/niryo_sorting_cell.desktop`, à copier aussi sur le Bureau :
```ini
[Desktop Entry]
Type=Application
Name=Niryo Sorting Cell
Exec=/home/<utilisateur>/niryo_vision_project/app/start_app.sh
Icon=applications-engineering
Terminal=false
```
Sur le Bureau : clic droit sur l'icône → **Autoriser le lancement**.

## 6. Lancement en simulation

**Avec l'application (conseillé)** : lancer l'application (icône ou `app/start_app.sh`), garder **Simulation**, cliquer
**Launch simulation** et attendre 2 à 3 minutes que la ligne d'état affiche `engine: running`.

**À la main** :
```bash
# terminal 1
source /opt/ros/noetic/setup.bash && source ~/catkin_ws_niryo/install/setup.bash
roslaunch ~/niryo_vision_project/launch/sim_real_gripper.launch
# terminal 2, environ 90 s plus tard
source /opt/ros/noetic/setup.bash && source ~/catkin_ws_niryo/install/setup.bash
bash ~/niryo_vision_project/station/setup_scene.sh      # doit afficher "fixed gripper: 1" et "soft jaw pads loaded: 2"
python3 ~/niryo_vision_project/app/sorting_gui.py       # puis cliquer "Start engine"
```

## 7. Utilisation de l'application

| Commande | Action |
|---|---|
| Simulation / Real robot | Choix du mode (pour le changer, relancer l'application). |
| Robot IP | Adresse du robot réel (par défaut `169.254.200.200` en câble Ethernet direct). |
| Scan network | Cherche un robot (port ROS 11311) aux adresses Niryo connues et sur le réseau local. |
| Test connection | Vérifie le robot sans le bouger : maître ROS, topics, état matériel, type de moteurs, caméra. |
| Connect | Connecte l'application au robot réel. |
| Launch simulation | Lance Gazebo, construit la scène, démarre le moteur. |
| Start engine / Shutdown | Démarre le moteur / arrête le moteur (et la simulation si l'application l'a lancée). |
| START | Mode automatique : le convoyeur avance jusqu'au capteur, puis saisie ou passage, et ainsi de suite. |
| STOP | Arrête le robot et le convoyeur. **Reset** est ensuite obligatoire avant START. |
| Reset | Efface l'état d'arrêt / de collision. |
| Open gripper | Ouvre la pince (seulement à l'arrêt ou en erreur). |
| Speed % | Vitesse du bras pour les cycles suivants. |
| Dry run + case | Mouvement complet sans cube à 10 %, vers la case choisie. |
| + Red / Green / Blue cube | Simulation : crée un cube neuf à l'entrée du convoyeur (refusé si l'entrée est occupée). |
| Colours to sort | Couleurs à saisir ; les autres passent le capteur et l'opérateur les retire. |
| Drop cells | Case par couleur (`r1c1`, `r1c3`, `r2c2`, `r3c1`, `r3c3`). |
| Allow mixed colours in a stack | Autorise plusieurs couleurs dans une même pile. |
| Clear counters / Clear grid | Remise à zéro des compteurs / retrait des cubes de la grille (simulation) ou remise à zéro de la mémoire des piles (robot réel, après avoir vidé la grille à la main). |

États affichés : `IDLE`, `WAITING_FOR_PIECE`, `MOVE_TO_OBSERVATION`, `PERCEPTION`, `PLANNING`, `MOVING_TO_PREGRASP`, `GRASPING`,
`LIFTING`, `MOVING_TO_DESTINATION`, `RELEASING`, `VERIFYING`, `COMPLETED`, `SKIPPING`, `STOPPED`, `ERROR`.

## 8. Modifications apportées (et pourquoi)

### 8.1 Montage de la pince corrigé
Dans le modèle de simulation du Ned2, la pince était montée tournée : les mors se fermaient selon l'axe `z` de `tool_link` au lieu
de l'axe `y`, et les pointes des mors n'étaient pas au TCP par défaut. Les cubes s'échappaient ou étaient saisis décentrés. La copie
dans `description/` modifie `joint_to_gripper` en `xyz="0.0054 0.0008 0.0146"`, `rpy="-pi/2 pi/2 0"`. Résultat (mesuré avec TF et dans
Gazebo) : pointes des mors en `tool_link (0.085, ±0.010, 0)`, TCP − milieu des mors = 0,1 mm. Les conventions du vrai Ned2 sont alors
valables en simulation : TCP par défaut `(0.085, 0, 0)`, pose avec `pitch = 1.57`, `roll = 0`, `yaw` = angle de la pince.

### 8.2 Patins souples sur les mors
Paramètres de contact Gazebo sur les deux mors (`mors_1`, `mors_2`) : `mu1 = mu2 = 1.0`, `kp = 1e5`, `kd = 10`, `minDepth = 0.0005`,
`maxVel = 0.01`. Prise stable, plus d'éjection du cube.

### 8.3 Assistance de prise (simulation uniquement)
Le modèle de cube de la simulation n'a pas de frottement en torsion : le cube tournait entre les mors et glissait pendant le
transport. `grasp_assist.py` (200 Hz) attache le cube au milieu des mors quand la pince est fermée dessus (articulations des mors
entre −0,003 et 0,0015 pendant 0,15 s et un cube à moins de 15 mm) et ne le libère qu'à l'ouverture. Il affiche `SLIP-WARN` si la pince
se ferme sur rien. **C'est uniquement un contournement pour la simulation ; il n'est jamais lancé avec le robot réel.**

### 8.4 Mouvements sûrs (choix de l'IK)
- `inverse_kinematics` du wrapper Niryo n'est pas déterministe : il est relancé, et renvoie l'erreur −232 sans solution.
- Pour chaque prise, le yaw est choisi parmi le yaw du cube + k·90°, et les **poses d'approche et de descente sont choisies en paire**
  avec un saut articulaire < 0,6 rad et une marge ≥ 0,15 rad aux butées. Cela a supprimé les grandes rotations du poignet (environ 110°).
- Le yaw de dépôt est celui qui donne le plus petit déplacement articulaire avec une marge ≥ 0,3 rad.
- Les grands déplacements sont en espace articulaire ; les lignes droites ne servent qu'aux petits mouvements verticaux (descente,
  levage, retrait), car Niryo refuse une ligne droite qui fait tourner le poignet.

### 8.5 Caméra et vision
- Caméra du poignet 640 × 480, pose d'observation `(0.188, −0.030, 0.147)` regardant le convoyeur.
- Seuils HSV : rouge 0–6 et 174–179, vert 40–65, bleu 103–118, S ≥ 120, V ≥ 60.
- Filtres : zone d'intérêt sur le convoyeur (x 0,16–0,34 m, y −0,33–0,33 m) et aire relative à l'aire attendue d'un cube de 20 mm à la
  hauteur actuelle de la caméra (0,5× à 2×). Orientation par `minAreaRect`.
- Erreur mesurée par rapport à Gazebo : 0,5 à 2,5 mm en position, 0,8 à 1,2° en orientation.

### 8.6 Simulation du convoyeur
Comme le convoyeur Niryo : vitesse maximale 0,070 m/s à 100 % (50 % utilisé), capteur IR à y = −0,05 m, **actif à l'état bas**, tapis de
y = 0,34 à −0,318 m. Mêmes appels que le wrapper Niryo (`set_conveyor`, `control_conveyor`, `unset_conveyor`, lecture IR) : le moteur
utilise le même code pour le convoyeur réel.

### 8.7 Grille de dépôt et empilement
Grille 3 × 3 centrée en `(0, 0.25)`, pas de 31,5 mm. Seuls les coins et le centre sont utilisés (`r1c1`, `r1c3`, `r2c2`, `r3c1`, `r3c3`) :
la pince ouverte (environ 35 mm) toucherait une pile dans une case voisine. Niveaux à z = 0,010 + 0,020·n m, hauteur de transport
0,13 m au-dessus de la grille. Cases par défaut : rouge `r3c3`, vert `r2c2`, bleu `r1c1`. Pile pleine (4) → case libre suivante.

### 8.8 Vitesse et arrêt
- Vitesse du bras réglée par `set_arm_max_velocity(30)` (la simulation la remet à 10 % à chaque démarrage ; le script de saisie la
  règle à chaque cycle).
- **Stop** = annulation de l'ordre en cours + `stop_command` de Niryo. Le bras décélère pendant environ 2 à 3 s (mesuré ≤ 0,05 rad après
  la commande), puis Niryo signale une collision ; **Reset** efface l'indicateur de collision et le mode apprentissage.

### 8.9 Chemin « robot réel »
Le vrai Ned2 envoie un flux caméra **compressé** (`/niryo_robot_vision/compressed_video_stream`) et les paramètres de son objectif
(`/niryo_robot_vision/camera_intrinsics`, distorsion corrigée avec OpenCV). La description du robot réel n'a pas de repère caméra : la
pose de la caméra est calculée depuis `wrist_link` plus le décalage fixe de la description caméra Niryo (0,0385 m, yaw −90° + 10°).
Ce chemin a été validé en simulation : erreur de vision 0,7 mm, erreur de dépôt 0,3 mm.

## 9. Paramètres principaux

Moteur (`app_station.py`, paramètres privés ROS) : `_sim:=true|false`, `_cam:=raw|compressed`, `_camtopic:=…`, `_infotopic:=…`,
`_campose:=tf|wrist`, `_ir_active_low:=true|false`.

Commandes JSON sur `/app/command` : `start`, `stop`, `reset`, `open`, `spawn {color}`, `set_wanted {colors}`, `set_cell {color, cell}`,
`set_speed {value}`, `set_mixed {value}`, `dry_run {cell, speed}`, `clear_grid`, `clear_counts`.
Exemple : `rostopic pub -1 /app/command std_msgs/String "data: '{\"cmd\": \"start\"}'"`.

Script de saisie (`belt_pick_real.py go [observe] [speed=N] [tspeed=N] [only=red,blue] [place=x,y,z] [carrygrid=Z] [dry=x,y,yaw]
[cam=raw|compressed] [camtopic=…] [infotopic=…] [campose=tf|wrist] [real]`).

## 10. Robot réel

**État : préparé et testé en simulation, pas encore validé sur le matériel.**

1. Câble Ethernet entre le robot (panneau arrière) et le PC. Adresse par défaut du Ned2 : `169.254.200.200`.
2. VirtualBox : Configuration → Réseau → **Adapter 2** → *Accès par pont* → la carte **Ethernet** du PC. Dans Ubuntu (la deuxième carte
   s'appelle en général `enp0s8`) :
   ```bash
   nmcli connection add type ethernet ifname enp0s8 con-name niryo-direct ipv4.method manual \
       ipv4.addresses 169.254.200.10/16 ipv4.never-default yes ipv6.method ignore connection.autoconnect yes
   nmcli connection up niryo-direct && ping -c 3 169.254.200.200
   ```
3. Dans l'application : **Real robot** → **Test connection** → **Connect** → **Start engine** → **Dry run à 10 %** d'abord, puis un cube.
4. À vérifier sur la cellule réelle : polarité du capteur IR (`_ir_active_low`), seuils de couleur sous l'éclairage réel, décalage de la
   caméra (cube posé à une position connue), sens du convoyeur.
5. Sécurité : une personne à l'**arrêt d'urgence matériel**, personne dans l'espace du robot, démarrage à 10 %.

## 11. Tests

```bash
source /opt/ros/noetic/setup.bash && source ~/catkin_ws_niryo/install/setup.bash
python3 -u ~/niryo_vision_project/tests/run_all_tests.py         # complet, environ 30 min
python3 -u ~/niryo_vision_project/tests/run_all_tests.py --quick # sans le test de pile de 4
```
Il lance la simulation si besoin, ouvre l'application et vérifie : fichiers, scène, interface, démarrage du moteur, relais caméra,
refus des commandes incorrectes, test à blanc, saisie de chaque couleur, couleur ignorée, pile multicolore, pile de 4 et case libre
suivante, arrêt pendant le levage, reset, vidage grille / compteurs, chemin caméra « réel », moteur en mode robot réel.
Rapport dans `~/niryo_diag/test_report_<heure>.txt`.

Dernier résultat (14/12/2026) : **26 / 26 réussis** en 29 min ; erreur de dépôt ≤ 3,6 mm, inclinaison ≤ 0,4°, mouvement après stop ≤ 0,05 rad.

![Tests](docs/images/tests.png)

## 12. Problèmes fréquents

| Problème | Solution |
|---|---|
| `engine already running` | Fermer l'application (répondre *Yes* pour arrêter le moteur), ou `pkill -f "niryo_vision_project/(station|app)/"`. |
| Les boutons ne font rien | La ligne d'état doit afficher `engine: running` ; cliquer **Start engine**. |
| START refusé | Après STOP ou ERROR, cliquer d'abord **Reset**. |
| Simulation lente | Normal dans une VM (facteur temps réel environ 0,4) ; un cycle dure environ 2 min. |
| L'icône ne se lance pas | Clic droit → *Autoriser le lancement* ; voir `~/niryo_diag/app_gui_log.txt`. |
| Robot réel introuvable | `ping 169.254.200.200` ; vérifier le câble, la carte en mode pont et l'adresse du robot. |

## 13. Limites et sécurité

- `grasp_assist.py` est uniquement un contournement pour la simulation.
- Le STOP logiciel est une décélération contrôlée d'environ 2 à 3 s ; l'**arrêt d'urgence matériel** reste la vraie sécurité.
- Les seuils de couleur et le décalage de la caméra doivent être vérifiés en conditions réelles.
- Les scripts attendent le dépôt dans `~/niryo_vision_project` et ned_ros dans `~/catkin_ws_niryo`.

## 14. Licence

**PolyForm Noncommercial 1.0.0** (voir `LICENSE`).
- Utilisation **libre pour l'enseignement, la recherche et l'usage personnel**, y compris les modifications et le partage, à condition de
  garder la ligne `Required Notice` avec le nom de l'auteur.
- **Toute utilisation commerciale** nécessite l'accord écrit de l'auteur : contacter Sadok Lajmi sur
  [LinkedIn](https://www.linkedin.com/in/sadok-lajmi-76747130a).

## 15. Auteur

**Sadok Lajmi** – étudiant en Génie Informatique Industrielle, ENET'Com Sfax (Tunisie).
