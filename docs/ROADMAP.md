# Plan d'Action & Dossier d'Architecture — Astérix 2-9

**Astérix 2-9** (*Autonomous Embedded Guidance, Isolation & Simulation*) est un banc complet de logiciel de vol embarqué, jumeau numérique orbital 6-DoF et station sol Mission Control 3D pour un CubeSat 3U en orbite basse (LEO).

---

## 1. Vision & Objectif Portfolio

Ce projet est conçu pour répondre directement aux attentes des équipes **Systems Engineering**, **Flight Software (FSW)**, **GNC** et **Embedded Systems** de l'industrie spatiale (Airbus Defence and Space, Thales Alenia Space, ArianeGroup, CNES, The Exploration Company, MDA Space, Rocket Lab) :

- **Architecture Bord / Sol rigoureuse** : séparation stricte entre le calculateur de vol (`fsw/`, C++20), le simulateur physique de l'environnement spatial (`sim/`, Python 3.12) et le segment sol opérateur (`ground-station/`, TypeScript + React + Three.js).
- **Standards spatiaux réels** : paquets binaires inspirés de **CCSDS 133.0-B-2** (Space Packet Protocol) et **ECSS PUS** (Services TC/TM, ACK/NACK, CRC-16 CCITT-FALSE), zéro allocation dynamique dans la boucle temps réel 10 Hz, couche d'abstraction matérielle (**HAL**) prête pour portage HIL sur STM32 / FreeRTOS.
- **Sûreté de fonctionnement (FDIR)** : détection, isolation et récupération autonome de pannes injectables en direct (sous-tension batterie, blocage de roue à réaction, dérive/gel de gyroscope, surchauffe thermique, perte de lien sol).
- **Vérification & Validation (V&V)** : tests unitaires C++ (`ctest`), tests d'intégration SIL (`pytest`), campagne **Monte-Carlo (100 simulations)** avec graphiques d'enveloppe de performance et intégration continue GitHub Actions.

---

## 2. Architecture Globale (Software-in-the-Loop)

```mermaid
flowchart LR
    subgraph FSW["Flight Segment - C++20 (10 Hz RT Loop)"]
        HAL["HAL Interface (HIL-ready)"]
        CCSDS_C["CCSDS Codec & CRC-16"]
        ADCS["ADCS (MEKF + B-dot + PD + Desat)"]
        FSM["Mode Manager (5 Modes)"]
        FDIR["FDIR Engine & Watchdog"]
        REC["Blackout Ring Buffer"]
        HAL --> ADCS --> FSM
        HAL --> FDIR --> FSM
        CCSDS_C <--> FSM
        FSM --> REC
    end

    subgraph SIM["Orbital Digital Twin & SIL Plant - Python 3.12"]
        ORB["Orbit Propagator (RK4 + J2 + Eclipse)"]
        DYN["Rigid Body 6-DoF & Actuators"]
        ENV["EPS, Thermal & Noisy Sensors"]
        GS_VIS["Ground Visibility (Toulouse / Toronto / Svalbard)"]
        FAULT["Live Fault Injector"]
        BRIDGE["UDP <-> WebSocket & REST Bridge"]
        ORB --> ENV --> DYN
        ORB --> GS_VIS
        FAULT --> ENV
        FAULT --> DYN
        DYN <--> BRIDGE
        ENV <--> BRIDGE
        GS_VIS --> BRIDGE
    end

    subgraph GS["Ground Segment - Mission Control 3D (React + Three.js)"]
        VIEW3D["3D Orbit & CubeSat Quaternion View"]
        TM_PLOT["Live Telemetry & EPS/ADCS Plots"]
        TC_CMD["CCSDS Telecommand Console"]
        FDIR_UI["1-Click Fault Injection & FDIR Log"]
        HEX_INSP["CCSDS Hex Frame Inspector"]
    end

    FSW <-- "Binary CCSDS TM/TC over UDP" --> BRIDGE
    BRIDGE <-- "JSON Telemetry & Commands over WS/REST" --> GS
```

---

## 3. Spécifications Techniques du CubeSat Astérix 2-9

| Paramètre | Spécification retenue | Justification ingénierie |
| :--- | :--- | :--- |
| **Format & Masse** | CubeSat 3U ($10 \times 10 \times 30\text{ cm}$), $m = 4.0\text{ kg}$ | Standard CubeSat représentatif d'une mission d'observation / IoT |
| **Tenseur d'inertie** | $\mathbf{I} = \mathrm{diag}(0.035,\; 0.035,\; 0.009)\text{ kg}\cdot\text{m}^2$ | Symétrie 3U réaliste (axe Z allongé, couplage gyroscopique non nul) |
| **Orbite de référence** | LEO Héliosynchrone (SSO) : altitude $550\text{ km}$, inclinaison $97.6^\circ$ | Perturbation gravitationnelle $J_2$ et alternance jour/éclipse réaliste (~35 min d'ombre / 95 min d'orbite) |
| **Stations Sol (visibilité)** | Toulouse (FR), Toronto (CA), Svalbard (NO) — masque d'élévation $10^\circ$ | Enregistrement embarqué pendant les blackouts et vidage (*dump*) au passage sol |
| **Système Électrique (EPS)** | Bus régulé $12\text{ V}$, batterie Li-Ion $40\text{ Wh}$ ($3.33\text{ Ah}$), panneaux déployables ($12\text{ W}$ crête) | Bilan de puissance dynamique selon vecteur Soleil, attitude et mode actif |
| **Actionneurs ADCS** | 3 roues à réaction orthogonales ($\pm 2\text{ mN}\cdot\text{m}$, $H_{\max} = 15\text{ mN}\cdot\text{m}\cdot\text{s}$) + 3 magnéto-coupleurs ($\pm 0.2\text{ A}\cdot\text{m}^2$) | Contrôle 3 axes fin + dé-tumbling B-dot + désaturation magnétique |
| **Capteurs ADCS** | Gyroscope 3 axes (biais + bruit), Magnétomètre 3 axes, Capteurs solaires grossiers (6 faces, inactifs en éclipse) | Observabilité variable en éclipse nécessitant un filtre MEKF robuste |
| **Cadence Flight Software** | Boucle déterministe $10\text{ Hz}$ ($100\text{ ms}$), sans allocation dynamique dans le cycle | Contraintes temps réel strictes type avionique / embarqué critique |

---

## 4. Matrice FDIR / FMECA (Sûreté de Fonctionnement)

| ID | Panne injectable | Mode de défaillance & Détection | Persistence | Action d'isolation & Récupération autonome |
| :--- | :--- | :--- | :--- | :--- |
| **FDIR-01** | **EPS Under-Voltage** (dégradation panneau / surconsommation) | Tension batterie $V_{\text{bat}} < 10.8\text{ V}$ ou $SoC < 20\%$ | 5 cycles ($0.5\text{ s}$) | Coupure immédiate Payload, transition forcée vers `SAFE`, orientation panneaux vers le Soleil (Sun-Pointing) jusqu'à $SoC > 35\%$ |
| **FDIR-02** | **Reaction Wheel Stall / Saturation** (blocage ou frottement excessif roue $i$) | Vitesse roue figée malgré couple commandé ou $\|H_{\text{rw}}\| > 90\%\; H_{\max}$ | 4 cycles ($0.4\text{ s}$) | Isolation de la roue fautive / bascule désaturation magnétique MTQ renforcée, repli temporaire en `SAFE` si erreur d'attitude $> 15^\circ$ |
| **FDIR-03** | **Gyro Drift / Stuck Sensor** (biais brutal ou valeur figée gyroscope) | Innovation MEKF $\|\nu\| > 3\sigma$ sur 5 cycles ou variance nulle sur capteur actif | 5 cycles ($0.5\text{ s}$) | Exclusion du gyroscope du vecteur de mesure MEKF (mode dégradé magnétomètre + capteur solaire) et levée d'alerte TM critique |
| **FDIR-04** | **Thermal Runaway / Overheat** (surchauffe OBC ou batterie) | $T_{\text{OBC}} > 65^\circ\text{C}$ ou $T_{\text{bat}} > 50^\circ\text{C}$ | 6 cycles ($0.6\text{ s}$) | Délestage Payload + limitation couple roues, passage `SAFE`, attitude passive minimisant le flux solaire direct |
| **FDIR-05** | **Ground Contact Loss / Watchdog** (perte TC > seuil ou blocage tâche) | Timer de perte commande sol expiré ($> T_{\text{watchdog}}$ configurable) | Immédiat à expiration | Repli automatique en `SAFE` avec conservation des logs critiques dans le *Flight Recorder* jusqu'au prochain passage sol |

---

## 5. Plan d'Action Détaillé en 7 Phases

### Phase 0 — Setup Environnement, Toolchains & Squelette *(Terminée à l'issue de cette préparation)*
- **Objectifs** : Initialiser le dépôt Git `Astérix 2-9`, installer la toolchain C++20/CMake/Ninja, configurer l'environnement Python 3.12 (`uv`), installer le frontend React/TypeScript/Three.js (`npm`), installer `gh`.
- **Critères de validation** : `g++ -std=c++20` compile un binaire test, `uv run python` importe toutes les libs scientifiques, `npx tsc` et `npx vite` répondent sans erreur.

### Phase 1 — Protocole Binaire CCSDS & ICD (`docs/ICD_CCSDS.md`, `fsw/`, `sim/`)
- **Livrables** :
  - Spécification complète **Interface Control Document** (`docs/ICD_CCSDS.md`) : en-tête primaire CCSDS Space Packet 6 octets (`Version=0`, `Type=TM/TC`, `APID`, `SeqFlags`, `SeqCount`, `DataLength`), en-tête secondaire PUS (Service/Subtype, Timestamp mission), payload typé, et checksum **CRC-16/CCITT-FALSE**.
  - Définition des APIDs (`0x010` HK Telemetry, `0x020` ADCS/GNC, `0x030` FDIR Event, `0x040` Blackout Dump, `0x100` Telecommands, `0x101` TC ACK/NACK).
  - Double implémentation bit-à-bit cohérente : `fsw/include/ccsds.hpp` + `fsw/src/ccsds.cpp` (C++20, sans allocation tas) et `sim/asterix_sim/ccsds.py` (Python `struct`).
- **Critères V&V** : Tests croisés (*cross-language round-trip*) C++ ↔ Python validant sérialisation, big-endianness, détection de corruption CRC-16 et gestion de paquets tronqués.

### Phase 2 — Flight Software C++20 (`fsw/`)
- **Livrables** :
  - `hal.hpp` / `hal_sim.cpp` : couche d'abstraction capteurs, actionneurs, horloge monotone, lien UDP et mémoire non volatile simulée (prête pour implémentation matérielle STM32).
  - `fsm.hpp` / `fsm.cpp` : machine à états stricte à 5 modes (`BOOT`, `DETUMBLING`, `SAFE`, `NOMINAL`, `PAYLOAD`) avec table de transitions autorisées et préconditions vérifiées.
  - `adcs.hpp` / `adcs.cpp` :
    - **MEKF** (*Multiplicative Extended Kalman Filter*) estimant le quaternion d'attitude $\hat{q}$ et le biais gyroscopique $\hat{b}$ à partir du gyroscope, magnétomètre et capteurs solaires (avec gestion automatique des périodes d'éclipse).
    - Loi **B-dot** pour le mode `DETUMBLING`.
    - Contrôleur **PD quaternion + feed-forward gyroscopique** sur roues à réaction (`NOMINAL` / `PAYLOAD` / `SAFE`) + loi de **désaturation magnétique** continue.
  - `flight_recorder.hpp` : *ring buffer* statique stockant les trames HK/FDIR pendant les blackouts hors visibilité sol et gérant leur retransmission ordonnée à l'acquisition du signal (AOS).
  - `scheduler.cpp` & `main.cpp` : boucle principale temps réel 10 Hz pilotée par horloge de simulation ou temps réel, avec `CMakeLists.txt` + `CTest`.
- **Critères V&V** : Suite de tests unitaires C++ (`fsw/tests/`) validant le B-dot, la convergence du MEKF (< $1.5^\circ$ RMS en nominal), toutes les transitions FSM légales/illégales et le wrap-around du *ring buffer*.

### Phase 3 — Moteur FDIR & Sûreté de Fonctionnement (`fsw/include/fdir.hpp`, `fsw/src/fdir.cpp`)
- **Livrables** :
  - Architecture générique à base de table de moniteurs (*Fault Monitors*) avec seuils configurables, compteurs de persistance (*debouncing* pour éviter les faux positifs), verrouillage (*latching*), et actions graduées (Alerte → Isolation composant → Transition mode `SAFE`).
  - Implémentation des 5 scénarios **FDIR-01 à FDIR-05** et télémétrie d'événements structurée (`EventID`, `Severity`, `Subsystem`, `RecoveryAction`, `Timestamp`).
  - Document d'analyse de sûreté `docs/FDIR_FMECA.md`.
- **Critères V&V** : Tests unitaires C++ dédiés vérifiant la non-déclenchement sur transitoires courts (< persistence), le déclenchement exact au seuil, l'isolation effective du sous-système défaillant et la récupération via télécommande de réarmement (`TC_FDIR_RESET`).

### Phase 4 — Jumeau Numérique Orbital 6-DoF & Pont SIL (`sim/`)
- **Livrables** :
  - `orbit.py` : propagateur orbital **RK4** avec champ gravitationnel $J_2$, transformation ECI ↔ ECEF ↔ Géodésique, modèle d'éclipse cylindrique/pénombre, champ géomagnétique dipolaire incliné, et calcul d'élévation pour Toulouse, Toronto et Svalbard.
  - `dynamics.py` : intégration 6-DoF des quaternions et vitesses angulaires ($\mathbf{I}\dot{\boldsymbol{\omega}} + \boldsymbol{\omega}\times(\mathbf{I}\boldsymbol{\omega} + \mathbf{H}_{rw}) = \boldsymbol{\tau}_{rw} + \boldsymbol{\tau}_{mtq} + \boldsymbol{\tau}_{pert}$), couples perturbateurs réalistes (gradient de gravité, traînée résiduelle, couple solaire).
  - `subsystems.py` : modèles EPS (irradiance solaire, décharge/charge batterie, courbe de tension), thermique (bilan radiatif Soleil/Terre/albedo + dissipation interne), et générateur de bruit/biais capteurs + injecteur de pannes (`FaultInjector`).
  - `bridge.py` & `server.py` : orchestration SIL synchronisée avec le binaire C++ `asterix_fsw.exe` via UDP binaire CCSDS, horloge simulée supportant **1x / 10x / 50x**, API REST + stream WebSocket vers le frontend, et capture des trames brutes hexadécimales.
- **Critères V&V** : Suite `pytest` vérifiant la conservation du moment cinétique sans couple externe, la cohérence de la période orbitale (~95.6 min à 550 km), les passages en éclipse, et un test d'intégration bout-en-bout Python ↔ `asterix_fsw.exe`.

### Phase 5 — Mission Control 3D & Injection de Pannes (`ground-station/`)
- **Livrables** :
  - Scène 3D **Three.js** duale ou basculable :
    1. **Vue Orbitale** : Terre texturée avec terminateur jour/nuit dynamique, cônes de visibilité des 3 stations sol, trace orbitale passée/future et position live du satellite.
    2. **Vue Attitude CubeSat 3U** : modèle 3D détaillé du 3U (corps anodisé, panneaux solaires déployés, lentille payload, vecteurs Soleil / Nadir / Champ Magnétique / Vitesse) animé à 60 FPS par les quaternions temps réel.
  - Tableau de bord opérateur dark-mode type salle de contrôle :
    - Bandeau statut mission (Mode FSM, AOS/LOS, accélérateur 1x/10x/50x, horloge mission MET, santé FDIR).
    - Courbes temps réel (vitesse angulaire $\boldsymbol{\omega}$, erreur de pointage, vitesses des 3 roues à réaction, SoC/Tension batterie, températures OBC/Batterie).
    - **Panneau d'Injection de Pannes** en 1 clic (FDIR-01 à FDIR-05) avec indicateur visuel de détection et récupération autonome.
    - **Console Télécommandes CCSDS** (`SET_MODE`, `SET_TARGET`, `FDIR_RESET`, `DUMP_RECORDER`, `PING`) + **Inspecteur Hexadécimal CCSDS** décodant les derniers paquets binaires TM/TC octet par octet.
- **Critères V&V** : `npm run build` et `npm run typecheck` sans erreur, vérification visuelle et fonctionnelle complète en live dans le navigateur (mode nominal + injection de pannes + dump blackout).

### Phase 6 — Campagne V&V, Monte-Carlo (100 runs) & CI/CD
- **Livrables** :
  - Script `sim/asterix_sim/monte_carlo.py` exécutant **100 simulations** avec conditions initiales aléatoires (taux de rotation initial jusqu'à $15^\circ/\text{s}$, orientation aléatoire, variation inertie $\pm 5\%$, pannes aléatoires).
  - Génération automatique dans `sim/reports/` de graphiques de publication (`detumbling_time_hist.png`, `pointing_error_envelope.png`, `fdir_recovery_metrics.png`) et d'un rapport synthétique.
  - Script unifié `scripts/run_sil.ps1` pour lancer FSW + SIL Bridge + Ground Station en une commande.
  - Workflow `.github/workflows/ci.yml` exécutant compilation C++20 + `ctest`, `pytest`, et `tsc` + `vite build`.
- **Critères V&V** : 100 % des tests C++ et Python passent, taux de succès de stabilisation et récupération Monte-Carlo documenté et reproductible.

### Phase 7 — Packaging GitHub Portfolio & Post LinkedIn
- **Livrables** :
  - `README.md` de niveau industriel : badges CI, schéma d'architecture, gif/visuels de démo, résultats Monte-Carlo, guide de lancement en 1 commande, documentation technique liée (`docs/`).
  - Création et publication du dépôt GitHub propre via `gh` (historique de commits clair et professionnel).
  - Rédaction de 2 versions du post LinkedIn (Anglais pour viser le marché international/Canada + Français si souhaité) optimisées pour les recruteurs et ingénieurs du spatial, avec structure hook → défi technique → résultats mesurés → appel à l'action.

---

## 6. Récapitulatif de l'Environnement Installé (Phase 0)

Tous les outils et dépendances ci-dessous ont été installés et vérifiés sur cette machine :

| Composant | Outil / Librairie | Version vérifiée | Statut |
| :--- | :--- | :--- | :--- |
| **Compilateur C++20** | WinLibs MinGW-w64 `g++` (POSIX/UCRT) | `16.2.0` | Vérifié (compile C++20 OK) |
| **Build & Debug C++** | `cmake` / `ninja` / `gdb` | `4.4.4` / `1.13.2` / `18.1` | Vérifié |
| **Gestionnaire Python** | `uv` + CPython | `uv 0.13.12` / `Python 3.12.13` | Vérifié (`sim/.venv`) |
| **Calcul & API Python** | `numpy`, `scipy`, `fastapi`, `uvicorn`, `websockets`, `pydantic`, `matplotlib` | `numpy 2.5.5`, `scipy 1.18.1`, `fastapi 0.166.0` | Vérifié (imports OK) |
| **Tests Python** | `pytest`, `pytest-asyncio`, `httpx` | `pytest 9.2.0` | Vérifié |
| **Frontend & 3D** | `Node.js`, `npm`, `React`, `Three.js`, `TypeScript`, `Vite`, `Tailwind CSS` | `Node v26.12.1`, `TS 5.9.3`, `Vite 6.4.6` | Vérifié (`ground-station/node_modules`) |
| **Git & Publication** | `git`, `GitHub CLI (gh)` | `git 2.45.1`, `gh 2.106.1` | Vérifié |
