(() => {
  const mvc = globalThis.PcdNavMVC;
  const model = mvc.createModel();
  const view = mvc.createView({ model, document, window });
  const controller = mvc.createController({ model, view, bridge: window.pcdnav, document, window });
  const ready = controller.start();
  window.pcdnavMVC = Object.freeze({ model, view, controller, ready });
})();
