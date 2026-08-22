# 📐 Métodos Matemáticos

> Esta wiki reúne herramientas matemáticas explicadas de forma progresiva y aplicadas a problemas de robótica, planificación, representación espacial y estimación. Actualmente se articula alrededor de dos grandes hojas: **Matrices de Transformación** y **Grafos**.

El objetivo no es presentar fórmulas de forma aislada, sino conectar intuición, teoría, representación computacional, código y aplicaciones reales.

<table>
<tr>
<td width="50%" align="center">
<img src="https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/05_frames_pose/05_pose_posicion_orientacion.png" alt="Pose, posición y orientación" width="95%"><br>
<b>Matrices de Transformación</b><br>
Representación de puntos, vectores, frames, poses y transformaciones espaciales.
</td>
<td width="50%" align="center">
<img src="https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/06_graph_slam/04_landmarks_slam.png" alt="Graph SLAM con landmarks" width="95%"><br>
<b>Grafos</b><br>
Relaciones, algoritmos, planificación, optimización y Graph SLAM.
</td>
</tr>
</table>

---

## 🧭 Qué encontrarás en esta wiki

La documentación está organizada en dos grandes áreas complementarias:

- 📐 **Geometría y representación espacial**, desarrollada en **Matrices de Transformación**.
- 🕸️ **Estructuras discretas, planificación y optimización**, desarrollada en **Grafos**.

Ambas convergen de forma natural en robótica: una pose necesita una representación geométrica, mientras que las relaciones entre poses, observaciones y restricciones pueden modelarse mediante grafos.

---

## 📚 Explorar la wiki

### 📐 Geometría y representación espacial

| Hoja | Qué encontrarás |
|---|---|
| [**Matrices de Transformación**](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformación) | Puntos y vectores, transformaciones lineales, transformaciones 2D y 3D, coordenadas homogéneas, frames, poses, composición e inversión, Euler/RPY, eje-ángulo, cuaterniones, SO(3), SE(3), álgebras de Lie y familias geométricas. |

### 🕸️ Estructuras discretas, planificación y optimización

| Hoja | Qué encontrarás |
|---|---|
| [**Grafos**](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos) | Fundamentos de grafos, representaciones computacionales, BFS, DFS, caminos mínimos, árboles, flujos, centralidad, aplicaciones robóticas, optimización sobre grafos y Graph SLAM. |

> Las páginas `Grafos-(2)`, `Grafos-(3)`, etc. son continuaciones físicas de una misma hoja lógica y por eso no aparecen como temas independientes.

---

## 🗺️ Mapa global

```mermaid
flowchart LR
    MM["Métodos Matemáticos"]

    MM --> MT["Matrices de Transformación"]
    MM --> G["Grafos"]

    MT --> F["Frames y poses"]
    MT --> SE["SO(3) y SE(3)"]

    G --> ALG["Algoritmos y planificación"]
    G --> OPT["Optimización sobre grafos"]

    F --> SLAM["Graph SLAM"]
    SE --> SLAM
    OPT --> SLAM
    ALG --> ROB["Robótica"]
    SLAM --> ROB

    ROB --> PF["Proyecto Final futuro"]

    click MT "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformación"
    click G "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos"
```

La relación central es importante: las matrices permiten expresar **dónde** está un objeto o un robot y cómo se relacionan distintos sistemas de referencia; los grafos permiten expresar **qué relaciones o restricciones existen** entre múltiples estados, poses, observaciones o tareas.

---

## 🎓 Cómo recorrer esta wiki

Una ruta recomendada depende del objetivo:

1. **Para geometría, cinemática, visión o robótica espacial:** comienza por [Matrices de Transformación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformación) y avanza desde fundamentos hasta frames, poses y SE(3).
2. **Para algoritmos, planificación o estructuras discretas:** comienza por [Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos) y avanza desde fundamentos hasta algoritmos y aplicaciones robóticas.
3. **Para optimización y SLAM:** combina ambas rutas. Las transformaciones relativas, las poses y los sistemas de referencia de la primera hoja se conectan directamente con las restricciones, errores y optimización de la segunda.

---

## 🧪 Código, imágenes y animaciones

El repositorio asociado contiene los scripts y recursos visuales utilizados para apoyar las explicaciones:

- 💻 [Código y recursos de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/tree/main/Grafos)
- 💻 [Código y recursos de Matrices de Transformación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/tree/main/Matrices%20de%20Transformaci%C3%B3n)

Las hojas explicativas enlazan el código completo cuando aporta valor y muestran únicamente los fragmentos necesarios para comprender el concepto estudiado.

---

## 🚧 Proyecto Final

> **TODO:** añadir aquí el Proyecto Final integrador cuando exista contenido real, código y recursos asociados.

Una futura integración natural podría combinar representación de poses, transformaciones relativas, restricciones y optimización, pero esta sección no debe presentar como existente un proyecto que todavía no se haya desarrollado.

---

## 🔗 Conexiones con el resto del ecosistema

Los conceptos de esta wiki aparecen de forma recurrente en robótica, visión por computador, navegación, SLAM, simulación y control.

Para mantener una única fuente de verdad, los enlaces concretos a otras hojas del ecosistema se incorporarán en los conceptos donde la relación sea realmente útil, evitando duplicar explicaciones completas.

---

## 🏠 Accesos

- 📚 [Wiki principal del ecosistema IvanCS-Chenfu](https://github.com/IvanCS-Chenfu/IvanCS-Chenfu/wiki)
- 💻 [Repositorio de Métodos Matemáticos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos)