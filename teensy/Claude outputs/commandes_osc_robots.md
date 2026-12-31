# Commandes OSC — référence des robots

Document de référence pour les six sketches. Les messages **reçus** sont
envoyés par Open Stage Control ou la Raspberry vers le robot ; les messages
**émis** partent du robot vers la console.

---

## Vue d'ensemble des sketches

| Sketch | Cible | Axes | Unité | Particularités |
|---|---|---|---|---|
| `Affect_synthe_sampl_teensy_02` | Teensy 4.0 | 1 servo (+1 auxiliaire) | degrés | audio complet, LED, batterie |
| `Affect_synthe_sampl_teensy_02_gourou` | Teensy 4.0 | identique au précédent | degrés | variante : batterie 2S, vref 3.29 |
| `servo_dynamixel_v4` | Teensy 4.0 | 1 servo + 2 roues AX-12A | degrés | audio complet, LED, batterie |
| `teensy_main_05` | Teensy 4.0 | 2 servos | µs | LED, températures, relais, batterie |
| `teensy_main_verboyau_01` | Teensy 4.0 | 6 servos | µs | ni LED ni températures, batterie |
| `Affect_esp32_simple_02` | XIAO ESP32-C3 | 2 servos | µs | autonome en OSC, LED, pas de batterie |
| `affect-esp32-teensy-04` | XIAO ESP32-C3 | — | — | relais OSC ↔ série vers une Teensy |

---

## Commandes communes à tous les sketches de mouvement

### Pilotage direct

| Message | Arguments | Fonction |
|---|---|---|
| `/servo1` | position | Pilote l'axe 1. Bascule automatiquement en mode 0. |
| `/servo2` … `/servo6` | position | Axes suivants, selon le sketch. |
| `/servo` | index 1-6, position | *(verboyau uniquement)* index d'axe calculé. |
| `/servo_hold` | 100-30000 | Délai en ms avant reprise du mode. Défaut 1000. |

L'unité est le **degré (0-180)** sur les sketches en degrés, la
**microseconde (700-2300)** sur ceux en microsecondes.

**Prise de main temporaire.** Pendant un mode 1 ou 2 — et pendant
`/marche` sur les sketches qui l'ont — une commande `/servo` prend la main
immédiatement. Dès que les `/servo` cessent pendant la durée réglée par
`/servo_hold`, la source précédente reprend la main depuis la position
atteinte, sans à-coup et **à l'identique** : ni l'intensité des modes ni
la vitesse et les angles de `/marche` ne sont modifiés par `/servo`.

Au retour sur `/marche`, le va-et-vient repart de la position courante et
bascule au prochain intervalle.

Trois commandes annulent une reprise en attente et rendent la main
définitivement : `/mode`, `/stop` et `/rec`. Un nouveau `/marche` fait de
même.

### Modes de mouvement

| Message | Arguments | Fonction |
|---|---|---|
| `/mode` | 0-2, *(0-100)* | 0 direct, 1 calme, 2 nerveux. 2ᵉ argument = intensité. |
| `/vitesse` | 0-100 | Vitesse en mode 1, nervosité en mode 2. |
| `/nervosite` | 0-100 | Alias de `/vitesse`. |
| `/amplitude` | 0-100 | Excursion utilisée à l'intérieur des bornes. |

Le mode 1 combine trois oscillateurs de périodes non harmoniques et une
dérive aléatoire lissée. Le mode 2 enchaîne soubresauts, micro-saccades et
suspensions à intervalles aléatoires.

### Limites dures

Ces bornes s'appliquent à **toutes** les sources de mouvement et sont
sauvegardées en mémoire non volatile.

| Message | Arguments | Fonction |
|---|---|---|
| `/set_limit` | *(servo)*, min, max | Réglage numérique explicite. |
| `/set_limit_min` | *(servo)* | Capture la position courante comme minimum. |
| `/set_limit_max` | *(servo)* | Capture la position courante comme maximum. |
| `/reset_limit` | *(servo)* | Rouvre la course complète. |
| `/get_limit` | — | Affiche les bornes sur le port série. |

### Limites propres aux modes automatiques

Elles restreignent les modes 1 et 2 **en plus** des limites dures, qui
restent prioritaires. Le pilotage direct et la relecture ne sont pas
concernés. Chaque mode a son propre jeu de bornes.

| Message | Arguments | Fonction |
|---|---|---|
| `/limit_min_mode1` | *(servo)* | Capture la position courante comme minimum du mode 1. |
| `/limit_max_mode1` | *(servo)* | Idem pour le maximum. |
| `/reset_limit_mode1` | *(servo)* | Rouvre la course complète pour le mode 1. |
| `/limit_min_mode2` | *(servo)* | Minimum du mode 2. |
| `/limit_max_mode2` | *(servo)* | Maximum du mode 2. |
| `/reset_limit_mode2` | *(servo)* | Rouvre la course complète pour le mode 2. |

### Offset mécanique

Décale la sortie physique sans toucher à la plage logique, pour amener le
palonnier au neutre sans démonter. Sauvegardé en mémoire non volatile.

| Message | Arguments | Fonction |
|---|---|---|
| `/offset_plus` | *(servo)* | Décale d'un cran vers le haut. |
| `/offset_moins` | *(servo)* | Décale d'un cran vers le bas. |

### Batterie

Disponible sur tous les sketches qui mesurent la batterie, c'est-à-dire
tous sauf `Affect_esp32_simple_02`. Les deux réglages sont sauvegardés en
EEPROM.

| Message | Arguments | Fonction |
|---|---|---|
| `/vref` | 2.5-4.0 | Référence analogique du convertisseur. Défaut 3.30. |
| `/cell` | 1-6 | Nombre de cellules de la batterie. Défaut 2. |
| `/bat_info` | — | Diagnostic de la chaîne de mesure. |

`/vref` se calcule par règle de trois : `vref × (tension au multimètre ÷
tension annoncée)`. Il absorbe à la fois l'écart de la référence réelle du
convertisseur et les tolérances des résistances, qui sont toutes des
erreurs proportionnelles.

`/cell` n'agit que sur la courbe de décharge. Les **résistances du pont
diviseur restent une donnée matérielle**, réglée en constantes au début de
chaque sketch : elles diffèrent d'un robot à l'autre et ne se changent pas
par OSC.

Le cran vaut **0,5°** sur les sketches en degrés, **5 µs** sur ceux en
microsecondes. L'amplitude maximale est de ±30° ou ±300 µs.

### Séquenceur

| Message | Arguments | Fonction |
|---|---|---|
| `/rec` | 0 ou 1 | 1 démarre l'enregistrement, 0 arrête et sauvegarde. |
| `/play` | 0/1, *(10-400)*, *(0/1)* | Lecture. Vitesse en %, puis bouclage. |
| `/play_end` | — | Termine le tour en cours, puis s'arrête. |
| `/seq_save` | — | Force une sauvegarde. |
| `/seq_clear` | — | Efface la séquence, mémoire et flash. |
| `/seq_info` | — | État du séquenceur. |

L'enregistrement capture les axes à 50 Hz, plus les événements LED et
samples là où ils existent. Les séquences survivent à une coupure
d'alimentation. Un fondu de 0,5 s assure la continuité au bouclage.

---

## Commandes par sketch

### Affect_synthe_sampl_teensy_02

Reprend l'intégralité des commandes communes, plus :

| Message | Arguments | Fonction |
|---|---|---|
| `/servo2` | 0-180 | Second servo, sans limites ni modes. |
| `/marche` | ms, min, max | Va-et-vient hérité de la v01. |
| `/transition` | 0-30 | Durée du fondu entre modes, en secondes. |
| `/stop` | — | Fige le mouvement instantanément. |
| `/led` | r, g, b, lum — 0-255 | Couleur de la bande NeoPixel. |
| `/led_enable` | 0 ou 1 | Suivi du niveau audio par les LED. Actif par défaut. |
| `/sample1` `/sample2` | nom | Déclenche un son sur la voie 1 ou 2. |
| `/NoteEnv` | 0 ou 1 | Ouvre ou ferme l'enveloppe du synthé. |
| `/waveform` | 0-12 | Forme d'onde de l'oscillateur. |
| `/waveformMod1` | Hz | Hauteur de base. |
| `/sine1` `/sine2` | Hz | Modulations de hauteur et de forme. |
| `/envelope` | attaque, decay, release en ms | Réglage de l'enveloppe. |
| `/rev` | niveau, taille, damping — 0.0-1.0 | Réverbération. |
| `/vol` | 0.0-1.0 | Volume général. |
| `/vol1` | canal 0-3, niveau | Niveau d'une entrée du mixeur. |
| `/grane` | freeze, pitch, vitesse | Effet granulaire. |
| `/seq_test` | — | Diagnostic du système de fichiers. |

**Émis** — sur la liaison série vers l'ESP32 :

| Message | Arguments | Cadence |
|---|---|---|
| `/bat` | pourcentage, tension | 1 fois par seconde |

### servo_dynamixel_v4

Mêmes commandes qu'Affect_synthe, à l'exception de `/servo2` et
`/seq_test`, plus :

| Message | Arguments | Fonction |
|---|---|---|
| `/marche` | ms, min, max | Va-et-vient. Déclenche les roues. |
| `/dynamixel` | 0 ou 1 | Autorise la rotation des roues. |
| `/roues` | 0 ou 1 | Alias de `/dynamixel`. |
| `/reverse` | 0 ou 1 | Inverse le sens global des roues. |
| `/home` | — | Recale les deux roues sur leur position clé. |

Les roues sont déclenchées au franchissement de 80 et 100°, **quel que
soit le mode** — y compris les modes 1 et 2 et la relecture.

**Émis** — sur la liaison série vers la Raspberry :

| Message | Arguments | Cadence |
|---|---|---|
| `/bat` | pourcentage, tension | 1 fois par seconde |

### teensy_main_05

Commandes communes sur deux axes, plus :

| Message | Arguments | Fonction |
|---|---|---|
| `/led` | r, g, b, lum — 0-255 | Bande de 45 NeoPixel. |

**Émis** — sur la liaison série vers la Raspberry :

| Message | Arguments | Cadence |
|---|---|---|
| `T1` / `T2` | température en °C | 1 fois par seconde |
| `/bat` | pourcentage, tension | 1 fois par seconde |

### teensy_main_verboyau_01

Commandes communes sur six axes, plus `/servo <index> <us>`.
Ni LED ni capteurs de température.

**Émis** : `/bat` sur la liaison série, une fois par seconde.

### Affect_esp32_simple_02

Robot autonome : il reçoit l'OSC directement par WiFi, sans Teensy.
Commandes communes sur deux axes, plus :

| Message | Arguments | Fonction |
|---|---|---|
| `/led` | r, g, b, lum — 0-255 | Bande NeoPixel. |
| `/lissage` | 0-100 | Filtrage de la consigne. 0 = réaction immédiate. |
| `/refresh` | 50-333 | Fréquence de rafraîchissement des servos, en Hz. |

Pas de mesure de batterie sur cette version, donc ni `/vref`, ni `/cell`,
ni `/bat_info`.

**Émis** — en OSC vers 192.168.2.10, port 9000 + valeur du DIP :

| Message | Arguments | Cadence |
|---|---|---|
| `/ping` | — | 1 fois par seconde |

### affect-esp32-teensy-04

Relais entre le réseau et la Teensy. Il ne traite aucune commande
lui-même : tout message OSC reçu est retransmis tel quel sur la liaison
série, sous forme de ligne texte `adresse arg1 arg2 …`.

**Émis** — en OSC vers 192.168.2.10, port 9000 + valeur du DIP :

| Message | Arguments | Cadence |
|---|---|---|
| `/ping` | adresse IP du robot, en texte | 1 fois par seconde |
| `/bat/<ip>` | pourcentage, tension | 1 fois par seconde |

L'adresse du second message intègre l'IP du robot, par exemple
`/bat/192.168.2.110`. Le point est un caractère valide dans une adresse
OSC. La valeur de batterie provient de la Teensy, qui l'envoie sur la
liaison série ; tant qu'aucune trame n'a été reçue, le message n'est pas
émis.

---

## Notes transversales

**Types d'arguments.** Les commandes entières acceptent aussi bien `50`
que `50.0` : le parseur remplit les deux tableaux d'arguments. Seules
`/vol`, `/vol1`, `/rev`, `/sine1`, `/sine2`, `/waveformMod1` et `/vref`
attendent réellement des valeurs décimales.

**Réglages persistants.** Limites dures, limites de mode, offsets, `vref`
et nombre de cellules sont tous conservés en EEPROM ou en NVS et relus au
démarrage. Une mémoire vierge redonne les valeurs par défaut.

**Index de servo.** Sur les sketches multi-axes, les commandes de limites
et d'offset acceptent un index d'axe en premier argument. Sans argument
elles agissent sur l'axe 1 — sauf `/reset_limit` et `/reset_limit_modeN`,
qui agissent alors sur tous les axes.

**Priorité des bornes.** Les limites dures l'emportent toujours sur les
limites de mode. Une borne de mode plus large que la limite dure n'a aucun
effet.

**Prise de main.** Toute commande directe interrompt un mode automatique,
une relecture ou un fondu en cours.
