(() => {
  const figure = document.querySelector('#pinhole');
  const slider = figure.querySelector('input');
  function draw() {
    const depth = Number(slider.value) / 100;
    const pixels = 900 * 0.002 / depth;
    const x = 180 + 16 * pixels;
    figure.querySelector('output').value = `${depth.toFixed(2)} m`;
    figure.querySelector('#pixel-dot').setAttribute('cx', x);
    figure.querySelector('#pixel-line').setAttribute('d', `M180 38H${x}`);
    figure.querySelector('figcaption').textContent =
      `焦距 900 px，点向右移 2 mm，在 ${depth.toFixed(2)} m 深处右移 ${pixels.toFixed(2)} px。`;
  }
  slider.addEventListener('input', draw);
  draw();
})();
