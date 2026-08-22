# 📐 Métodos Matemáticos

> Esta wiki reúne herramientas matemáticas que se reutilizan en robótica, visión por computador, control, planificación y SLAM. La idea no es estudiar fórmulas aisladas, sino disponer de hojas profundas y conectadas que sirvan de base para proyectos reales.

> **TODO:** añadir una imagen o GIF representativo del Proyecto Final de Grafos cuando la implementación de Graph SLAM 2D esté disponible.

---

## 🧭 Qué encontrarás en esta wiki

Actualmente la wiki se organiza en dos grandes líneas complementarias:

- 📐 **Transformaciones y geometría** — sistemas de referencia, matrices homogéneas y composición de transformaciones.
- 🕸️ **Matemática discreta, grafos y optimización** — estructuras de grafos, algoritmos, planificación, optimización y Graph SLAM.

---

## 📚 Explorar la wiki

### 📐 Transformaciones y geometría

| Hoja | Qué encontrarás | Nivel | Enlace |
|---|---|---|---|
| Matrices de Transformación | Herramientas para describir rotaciones, traslaciones y cambios entre sistemas de referencia. | Básico → Avanzado | [Abrir →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformación) |

### 🕸️ Grafos, planificación y optimización

| Hoja | Qué encontrarás | Nivel | Enlace |
|---|---|---|---|
| Grafos | Fundamentos, representación, BFS/DFS, caminos, MST, robótica, optimización, Graph SLAM y Proyecto Final. | Básico → Avanzado | [Abrir →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos) |

---

## 🧠 Mapa de la wiki

```mermaid
flowchart LR
    MM["Métodos Matemáticos"]
    MM --> MT["Matrices de Transformación"]
    MM --> G["Grafos"]

    MT --> ROB["Robótica"]
    MT --> CV["Visión por Computador"]
    G --> PLAN["Planificación"]
    G --> OPT["Optimización"]
    OPT --> SLAM["Graph SLAM"]
    MT --> SLAM
    SLAM --> PF["Proyecto Final: Graph SLAM 2D"]

    click MT "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformación" "Abrir Matrices de Transformación"
    click G "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos" "Abrir Grafos"
    click PF "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-proyecto-final-graph-slam-2d-integrado" "Abrir Proyecto Final"
```

---

## 🚀 Proyecto Final destacado

### Graph SLAM 2D integrado

El Proyecto Final de la hoja **Grafos** construye un backend SLAM 2D didáctico y reproducible. Combina representación de grafos, conectividad, ciclos, pesos, priors, incertidumbre, mínimos cuadrados, Jacobianos, loop closure y robustez.

Además utiliza conceptos de programación y testing y está preparado para ampliarse con datos procedentes de ROS2, Gazebo o Visión por Computador.

> **TODO:** añadir aquí la imagen/GIF principal y el vídeo cuando el proyecto esté implementado.

[📘 Ver Proyecto Final →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-proyecto-final-graph-slam-2d-integrado)

---

## 🛣️ Cómo recorrer esta wiki

```mermaid
flowchart LR
    A["Matrices de Transformación"]
    B["Grafos: fundamentos"]
    C["Algoritmos"]
    D["Grafos en robótica"]
    E["Optimización"]
    F["Graph SLAM"]
    G["Proyecto Final"]

    A --> E
    B --> C --> D --> E --> F --> G

    click A "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformación" "Abrir Matrices"
    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-fundamentos-de-grafos" "Abrir Fundamentos"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-algoritmos-fundamentales-en-grafos" "Abrir Algoritmos"
    click D "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4-grafos-aplicados-a-robotica" "Abrir Robótica"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-matematicas-para-optimizacion-en-grafos" "Abrir Optimización"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#6-graph-slam-y-slam-basado-en-grafos" "Abrir Graph SLAM"
    click G "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-proyecto-final-graph-slam-2d-integrado" "Abrir Proyecto Final"
```

---

## 🌐 Conexiones con otras wikis

```mermaid
flowchart LR
    MM["Métodos Matemáticos"]
    MM --> ROS["ROS2"]
    MM --> GZ["Gazebo"]
    MM --> CV["Visión por Computador"]
    MM --> MR["Manipulator Robot"]
    MM --> CTRL["Controladores"]
    MM --> PROG["Programación"]
```

| Wiki | Relación |
|---|---|
| [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) | Lleva algoritmos matemáticos a nodos, planners y sistemas distribuidos. |
| [Gazebo](https://github.com/IvanCS-Chenfu/Gazebo/wiki) | Permite validar geometría, navegación y SLAM en simulación. |
| [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) | Utiliza transformaciones, optimización, landmarks y grafos en reconstrucción/SLAM. |
| [Manipulator Robot](https://github.com/IvanCS-Chenfu/Manipulator-Robot/wiki) | Reutiliza transformaciones y planificación en espacios de configuración. |
| [Controladores](https://github.com/IvanCS-Chenfu/Controladores/wiki) | Complementa planificación y estimación con seguimiento y control. |
| [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) | Aporta Python, estructuras, testing y herramientas para implementar los métodos. |

---

[🏠 Volver a la Wiki Principal](https://github.com/IvanCS-Chenfu/IvanCS-Chenfu/wiki)
