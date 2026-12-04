import React from "react";
import ReactDOM from "react-dom/client";
import App from "./App";
import "./styles.css";
import "../tokens.css";
import "./hallmark.css";

ReactDOM.createRoot(document.getElementById("root")!).render(
  <React.StrictMode>
    <App />
  </React.StrictMode>,
);
