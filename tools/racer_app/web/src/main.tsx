import { render } from "preact";
import { Root } from "./Shell";
import "./style.css";
import "./drive.css";
import "./tune.css";
import "./live.css";

render(<Root />, document.getElementById("app")!);
