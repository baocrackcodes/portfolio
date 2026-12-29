const contactForm = document.querySelector('#business-inquiry');
const submitButton = contactForm.querySelector('button[type="submit"]');
const statusMessage = contactForm.querySelector('[role="status"]');

contactForm.addEventListener('submit', async (event) => {
  event.preventDefault();
  if (submitButton.disabled) return;

  submitButton.disabled = true;
  statusMessage.textContent = 'Sending your inquiry…';

  try {
    const response = await fetch(contactForm.action, {
      method: contactForm.method,
      body: new FormData(contactForm),
      headers: { Accept: 'application/json' },
    });

    if (!response.ok) {
      throw new Error('Form submission failed');
    }

    contactForm.reset();
    statusMessage.textContent = 'Thanks for reaching out. Your inquiry was sent. I will get back to you as soon as possible!';
  } catch {
    statusMessage.textContent = 'Your inquiry could not be sent. Please try again.';
  } finally {
    submitButton.disabled = false;
  }
});
