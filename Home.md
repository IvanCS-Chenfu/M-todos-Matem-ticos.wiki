# 📐 Métodos Matemáticos

> Esta wiki reúne herramientas matemáticas explicadas de forma progresiva y conectadas con robótica, planificación, representación espacial, estimación y SLAM. Actualmente se organiza alrededor de dos grandes hojas lógicas: **Matrices de Transformación** y **Grafos**.

La Home funciona como portada y mapa de navegación. Las explicaciones profundas, el código y los desarrollos matemáticos se encuentran dentro de cada hoja.

<table>
<tr>
<td width="50%" align="center">
<img src="https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/05_frames_pose/05_pose_posicion_orientacion.png" alt="Pose, posición y orientación" width="95%"><br>
<b>Matrices de Transformación</b><br>
Frames, poses, transformaciones 2D/3D, rotaciones y grupos geométricos.
</td>
<td width="50%" align="center">
<img src="https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/06_graph_slam/02_pose_graph_slam_basico.png" alt="Pose Graph SLAM 2D" width="95%"><br>
<b>Grafos</b><br>
Relaciones, algoritmos, planificación, optimización y Graph SLAM.
</td>
</tr>
</table>

---

## 🧭 Qué encontrarás aquí

### 📐 Geometría y representación espacial

**Matrices de Transformación** explica cómo representar puntos, vectores, frames, poses y transformaciones. Es la base geométrica necesaria para cinemática, visión, robótica y SLAM.

### 🕸️ Estructuras discretas, planificación y optimización

**Grafos** avanza desde nodos y aristas hasta algoritmos de búsqueda, aplicaciones robóticas, mínimos cuadrados, Graph SLAM y un Proyecto Final de Pose Graph 2D robusto.

---

## 📚 Explorar la wiki

### 📐 Geometría y representación espacial

| Hoja | Qué encontrarás | Nivel | Enlace |
|---|---|---|---|
| Matrices de Transformación | Transformaciones lineales y rígidas, coordenadas homogéneas, frames, poses, Euler/RPY, cuaterniones, SO(3), SE(3) y álgebras de Lie | Básico → avanzado | [Abrir →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformación) |

### 🕸️ Estructuras discretas, planificación y optimización

| Hoja | Qué encontrarás | Nivel | Enlace |
|---|---|---|---|
| Grafos | Teoría de grafos, representación computacional, algoritmos, robótica, optimización, Graph SLAM y Proyecto Final | Básico → avanzado | [Abrir →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos) |

> `Grafos-(2)`, `Grafos-(3)`, etc. son páginas físicas de continuación de la misma hoja lógica y no se presentan como temas independientes.

---

## 🧠 Mapa de la wiki

```mermaid
flowchart LR
    MM["Métodos Matemáticos"]
    MM --> MT["Matrices de Transformación"]
    MM --> G["Grafos"]

    MT --> FR["Frames y poses"]
    MT --> GEO["SO(3) · SE(3)"]
    G --> ALG["Algoritmos y planificación"]
    G --> OPT["Optimización"]
    G --> SLAM["Graph SLAM"]

    FR --> PF["Proyecto Final: Graph SLAM 2D robusto"]
    GEO --> PF
    OPT --> PF
    SLAM --> PF

    click MT "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformación" "Abrir Matrices de Transformación"
    click G "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos" "Abrir Grafos"
    click PF "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-proyecto-final-graph-slam-2d-robusto" "Abrir Proyecto Final"
```

---

## 🚀 Proyecto Final destacado

### Graph SLAM 2D robusto

![Pose Graph SLAM 2D](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/06_graph_slam/02_pose_graph_slam_basico.png)

El proyecto integra poses y transformaciones, grafos de restricciones, odometría con deriva, priors, loop closures, incertidumbre, mínimos cuadrados, funciones robustas, métricas y tests. La versión base utiliza datos sintéticos reproducibles y puede ampliarse posteriormente con landmarks, ROS2 o Gazebo.

**Conceptos principales:**

- poses y transformaciones relativas;
- vértices, aristas y conectividad;
- covarianza y matriz de información;
- priors y libertad de gauge;
- Gauss-Newton / Levenberg-Marquardt;
- cierres de bucle y asociación de datos;
- funciones robustas frente a outliers;
- validación cuantitativa y reproducibilidad.

[📘 Abrir Proyecto Final →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-proyecto-final-graph-slam-2d-robusto)

---

## 🛣️ Cómo recorrer esta wiki

### Ruta geométrica

```mermaid
flowchart LR
    A["Matrices: fundamentos"] --> B["Transformaciones 2D/3D"]
    B --> C["Frames y poses"]
    C --> D["SO(3) y SE(3)"]
    D --> P["Proyecto Final"]
    click A "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformación"
    click P "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-proyecto-final-graph-slam-2d-robusto"
```

### Ruta de grafos y SLAM

```mermaid
flowchart LR
    A["Fundamentos"] --> B["Representación"]
    B --> C["Algoritmos"]
    C --> D["Robótica"]
    D --> E["Optimización"]
    E --> F["Graph SLAM"]
    F --> P["Proyecto Final"]
    click A "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-fundamentos-de-grafos"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-matematicas-para-optimizacion-en-grafos"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-graph-slam-y-slam-basado-en-grafos"
    click P "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-proyecto-final-graph-slam-2d-robusto"
```

---

## 🌐 Conexiones con otras wikis

```mermaid
flowchart LR
    MM["Métodos Matemáticos"]
    MM --> ROS["ROS2"]
    MM --> GZ["Gazebo"]
    MM --> CV["Visión por Computador"]
    MM --> P["Programación"]
```

| Wiki | Relación principal |
|---|---|
| [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) | Integración de sensores, nodos, topics, launch y ejecución del sistema |
| [Gazebo](https://github.com/IvanCS-Chenfu/Gazebo/wiki) | Generación de movimiento y sensores simulados para experimentos |
| [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) | Estimación visual, features, geometría y SLAM visual |
| [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) | Python, organización del código y testing |

---

## 🔗 Accesos rápidos

- 📐 [Matrices de Transformación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformación)
- 🕸️ [Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- 🚀 [Proyecto Final — Graph SLAM 2D robusto](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-proyecto-final-graph-slam-2d-robusto)
- 💻 [Repositorio de Métodos Matemáticos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos)
- 🏠 [Wiki principal del ecosistema IvanCS-Chenfu](https://github.com/IvanCS-Chenfu/IvanCS-Chenfu/wiki)
