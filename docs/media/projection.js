(() => {
  const figure = document.querySelector('#projection');
  const slider = figure.querySelector('input');
  const point = figure.querySelector('#estimate');
  function draw() {
    const w = Number(slider.value);
    const s = (w + 5) / (w + 1);
    figure.querySelector('output').value = String(w);
    point.setAttribute('transform', `translate(${30 + 50 * s} 0)`);
    point.querySelector('text').textContent = `${s.toFixed(2)} mm`;
    figure.querySelector('figcaption').textContent =
      `最优平移 ${s.toFixed(2)} mm；近处残差 −${(s - 1).toFixed(2)} mm，远处残差 +${(5 - s).toFixed(2)} mm。`;
  }
  slider.addEventListener('input', draw);
  draw();
})();
