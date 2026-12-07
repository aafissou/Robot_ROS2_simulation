# Cahier des charges : Robot mobile en simulation sous ROS 2

## 1. Objectif
Faire naviguer un robot mobile simulé dans un environnement avec obstacles, avec ROS 2 et Gazebo, sans matériel.

## 2. Intérêt portfolio
Montre : ROS 2 (très demandé en robotique), capteurs simulés, navigation, travail sous Linux. Prépare le lien avec VAB-Smart.

## 3. Périmètre
Inclus : simulation d'un robot à deux roues avec capteur de distance (lidar), nœuds ROS 2 en Python, évitement d'obstacles, vidéo de démonstration.
Exclus : robot réel.

## 4. Technologies
Ubuntu (ou WSL2 sous Windows), ROS 2 (Humble ou Jazzy), Gazebo, Python (rclpy), RViz.

## 5. Exigences fonctionnelles
- F1. Installer et valider l'environnement : un robot simulé qui répond à `cmd_vel`.
- F2. Nœud de lecture du lidar (topic `/scan`) qui détecte l'obstacle le plus proche.
- F3. Nœud d'évitement d'obstacles : avance, s'arrête ou tourne devant un obstacle.
- F4. Nœud de suivi de point (aller à une position donnée) avec un contrôleur simple.
- F5. Fichier de lancement (`launch`) qui démarre la simulation et les nœuds.
- F6. Enregistrement d'une vidéo de la simulation.

## 6. Exigences non fonctionnelles
Paquet ROS 2 propre (`package.xml`, `setup.py`), nœuds documentés, README avec captures et commandes de lancement.

## 7. Livrables
Dépôt GitHub avec le paquet, vidéo ou GIF, README avec l'architecture des nœuds et topics (schéma).

## 8. Étapes
1. Installation (WSL2 ou Ubuntu) et premier tutoriel. 2. Robot qui bouge. 3. Lecture du lidar. 4. Évitement. 5. Navigation vers un point. 6. Launch file. 7. README et vidéo.

## 9. Critères de réussite
Le robot atteint un point cible en évitant au moins deux obstacles, sans collision, et la démonstration se lance avec une seule commande.

## 10. Pistes d'extension
Cartographie (SLAM), navigation Nav2, remplacement par le vrai robot VAB-Smart.
